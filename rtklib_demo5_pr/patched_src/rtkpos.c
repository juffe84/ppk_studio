/*------------------------------------------------------------------------------
* rtkpos.c : precise positioning
*
*          Copyright (C) 2007-2020 by T.TAKASU, All rights reserved.
*
* version : $Revision: 1.1 $ $Date: 2008/07/17 21:48:06 $
* history : 2007/01/12 1.0  new
*           2007/03/13 1.1  add slip detection by LLI flag
*           2007/04/18 1.2  add antenna pcv correction
*                           change rtkpos argin
*           2008/07/18 1.3  refactored
*           2009/01/02 1.4  modify rtk positioning api
*           2009/03/09 1.5  support glonass, gallileo and qzs
*           2009/08/27 1.6  fix bug on numerical exception
*           2009/09/03 1.7  add check of valid satellite number
*                           add check time sync for moving-base
*           2009/11/23 1.8  add api rtkopenstat(),rtkclosestat()
*                           add receiver h/w bias estimation
*                           add solution status output
*           2010/04/04 1.9  support ppp-kinematic and ppp-static modes
*                           support earth tide correction
*                           changed api:
*                               rtkpos()
*           2010/09/07 1.10 add elevation mask to hold ambiguity
*           2012/02/01 1.11 add extended receiver error model
*                           add glonass interchannel bias correction
*                           add slip detection by L1-L5 gf jump
*                           output snr of rover receiver in residuals
*           2013/03/10 1.12 add otl and pole tides corrections
*           2014/05/26 1.13 support beidou and galileo
*                           add output of gal-gps and bds-gps time offset
*           2014/05/28 1.14 fix bug on memory exception with many sys and freq
*           2014/08/26 1.15 add function to swap sol-stat file with keywords
*           2014/10/21 1.16 fix bug on beidou amb-res with pos2-bdsarmode=0
*           2014/11/08 1.17 fix bug on ar-degradation by unhealthy satellites
*           2015/03/23 1.18 residuals referenced to reference satellite
*           2015/05/20 1.19 no output solution status file with Q=0
*           2015/07/22 1.20 fix bug on base station position setting
*           2016/07/30 1.21 suppress single solution if !prcopt.outsingle
*                           fix bug on slip detection of backward filter
*           2016/08/20 1.22 fix bug on ddres() function
*           2018/10/10 1.13 support api change of satexclude()
*           2018/12/15 1.14 disable ambiguity resolution for gps-qzss
*           2019/08/19 1.15 fix bug on return value of resamb_LAMBDA()
*           2020/11/30 1.16 support of NavIC/IRNSS in API rtkpos()
*                           add detecting cycle slips by L1-Lx GF phase jump
*                           delete GLONASS IFB correction in ddres()
*                           use integer types in stdint.h
*-----------------------------------------------------------------------------*/
#include <stdarg.h>
#include "rtklib.h"
#include "vmf3_coeffs.h"

/* algorithm configuration -------------------------------------------------- */
#define STD_PREC_VAR_THRESH 0  /* pos variance threshold to skip standard precision */
                              /* solution: 0   = run every epoch, */
                              /*           0.5 = skip except for first*/

/* constants/macros ----------------------------------------------------------*/

#define SQR(x)      ((x)*(x))
#define SQRT(x)     ((x)<=0.0||(x)!=(x)?0.0:sqrt(x))
#define MIN(x,y)    ((x)<=(y)?(x):(y))
#define MAX(x,y)    ((x)>=(y)?(x):(y))
#define ROUND(x)    (int)floor((x)+0.5)

#define VAR_POS     SQR(30.0) /* initial variance of receiver pos (m^2) */
#define VAR_POS_FIX SQR(1e-4) /* initial variance of fixed receiver pos (m^2) */
#define VAR_VEL     SQR(10.0) /* initial variance of receiver vel ((m/s)^2) */
#define VAR_ACC     SQR(10.0) /* initial variance of receiver acc ((m/ss)^2) */
#define VAR_GRA     SQR(0.001) /* initial variance of gradient (m^2) */
#define INIT_ZWD    0.15     /* initial zwd (m) */

#define GAP_RESION  120      /* gap to reset ionosphere parameters (epochs) */

#define TTOL_MOVEB  (1.0+2*DTTOL)
                             /* time sync tolerance for moving-baseline (s) */

/* number of parameters (pos,ionos,tropos,hw-bias,phase-bias,real,estimated) */
#define NF(opt)     ((opt)->ionoopt==IONOOPT_IFLC?1:(opt)->nf)
#define NP(opt)     ((opt)->dynamics==0?3:9)
#define NI(opt)     ((opt)->ionoopt!=IONOOPT_EST?0:MAXSAT)
#define NT(opt)     ((opt)->tropopt<TROPOPT_EST?0:((opt)->tropopt<TROPOPT_ESTG?2:6))
#define NL(opt)     ((opt)->glomodear!=GLO_ARMODE_AUTOCAL?0:NFREQGLO)
#define NB(opt)     ((opt)->mode<=PMODE_DGPS?0:MAXSAT*NF(opt))
#define NR(opt)     (NP(opt)+NI(opt)+NT(opt)+NL(opt))
#define NX(opt)     (NR(opt)+NB(opt))

/* state variable index */
#define II(s,opt)   (NP(opt)+(s)-1)                 /* ionos (s:satellite no) */
#define IT(r,opt)   (NP(opt)+NI(opt)+NT(opt)/2*(r)) /* tropos (r:0=rov,1:ref) */
#define IL(f,opt)   (NP(opt)+NI(opt)+NT(opt)+(f))   /* receiver h/w bias */
#define IB(s,f,opt) (NR(opt)+MAXSAT*(f)+(s)-1) /* phase bias (s:satno,f:freq) */

/* poly coeffs used to adjust AR ratio by # of sats, derived by fitting to  example from:
   https://www.tudelft.nl/citg/over-faculteit/afdelingen/geoscience-remote-sensing/research/lambda/lambda */
static double ar_poly_coeffs[3][5] = {
    {-1.94058448e-01, -7.79023476e+00, 1.24231120e+02, -4.03126050e+02,  3.50413202e+02},
    {6.42237302e-01, -8.39813962e+00,  2.92107285e+01, -2.37577308e+01, -1.14307128e+00},
    {-2.22600390e-02,  3.23169103e-01, -1.39837429e+00, 2.19282996e+00, -5.34583971e-02}};

/* global variables ----------------------------------------------------------*/
static int statlevel=0;          /* rtk status output level (0:off) */
static FILE *fp_stat=NULL;       /* rtk status file pointer */
static char file_stat[1024]="";  /* rtk status file original path */
static gtime_t time_stat={0};    /* rtk status file time */

/* open solution status file ---------------------------------------------------
* open solution status file and set output level
* args   : char     *file   I   rtk status file
*          int      level   I   rtk status level (0: off)
* return : status (1:ok,0:error)
* notes  : file can constain time keywords (%Y,%y,%m...) defined in reppath().
*          The time to replace keywords is based on UTC of CPU time.
* output : solution status file record format
*
*   $POS,week,tow,stat,posx,posy,posz,posxf,posyf,poszf
*          week/tow : gps week no/time of week (s)
*          stat     : solution status
*          posx/posy/posz    : position x/y/z ecef (m) float
*          posxf/posyf/poszf : position x/y/z ecef (m) fixed
*
*   $VELACC,week,tow,stat,vele,veln,velu,acce,accn,accu,velef,velnf,veluf,accef,accnf,accuf
*          week/tow : gps week no/time of week (s)
*          stat     : solution status
*          vele/veln/velu    : velocity e/n/u (m/s) float
*          acce/accn/accu    : acceleration e/n/u (m/s^2) float
*          velef/velnf/veluf : velocity e/n/u (m/s) fixed
*          accef/accnf/accuf : acceleration e/n/u (m/s^2) fixed
*
*   $CLK,week,tow,stat,clk1,clk2,clk3,clk4,clk5,clk6
*          week/tow : gps week no/time of week (s)
*          stat     : solution status
*          clk1     : receiver clock bias GPS (ns)
*          clk2     : receiver clock bias GLO-GPS (ns)
*          clk3     : receiver clock bias GAL-GPS (ns)
*          clk4     : receiver clock bias BDS-GPS (ns)
*          clk5     : receiver clock bias IRN-GPS (ns)
*          clk6     : receiver clock bias QZS-GPS (ns)
*
*   $ION,week,tow,stat,sat,az,el,ion,ion-fixed
*          week/tow : gps week no/time of week (s)
*          stat     : solution status
*          sat      : satellite id
*          az/el    : azimuth/elevation angle(deg)
*          ion      : vertical ionospheric delay L1 (m) float
*          ion-fixed: vertical ionospheric delay L1 (m) fixed
*
*   $TROP,week,tow,stat,rcv,ztd,ztdf
*          week/tow : gps week no/time of week (s)
*          stat     : solution status
*          rcv      : receiver (1:rover,2:base station)
*          ztd      : zenith total delay (m) float
*          ztdf     : zenith total delay (m) fixed
*
*   $HWBIAS,week,tow,stat,frq,bias,biasf
*          week/tow : gps week no/time of week (s)
*          stat     : solution status
*          frq      : frequency (1:L1,2:L2,...)
*          bias     : h/w bias coefficient (m/MHz) float
*          biasf    : h/w bias coefficient (m/MHz) fixed
*
*   $SAT,week,tow,sat,frq,az,el,resp,resc,vsat,snr,fix,slip,lock,outc,slipc,rejc,icbias,bias,bias_var,lambda
*          week/tow : gps week no/time of week (s)
*          sat/frq  : satellite id/frequency (1:L1,2:L2,...)
*          az/el    : azimuth/elevation angle (deg)
*          resp     : pseudorange residual (m)
*          resc     : carrier-phase residual (m)
*          vsat     : valid data flag (0:invalid,1:valid)
*          snr      : signal strength (dbHz)
*          fix      : ambiguity flag  (0:no data,1:float,2:fixed,3:hold,4:ppp)
*          slip     : cycle-slip flag (bit1:slip,bit2:parity unknown)
*          lock     : carrier-lock count
*          outc     : data outage count
*          slipc    : cycle-slip count
*          rejc     : data reject (outlier) count
*          icbias   : interchannel bias (GLONASS)
*          bias     : phase bias
*          bias_var : variance of phase bias
*          lambda   : wavelength
*
*-----------------------------------------------------------------------------*/
extern int rtkopenstat(const char *file, int level)
{
    gtime_t time=utc2gpst(timeget());
    char path[1024];

    trace(3,"rtkopenstat: file=%s level=%d\n",file,level);

    if (level<=0) return 0;

    reppath(file,path,time,"","");

    if (!(fp_stat=fopen(path,"w"))) {
        trace(1,"rtkopenstat: file open error path=%s\n",path);
        return 0;
    }
    strcpy(file_stat,file);
    time_stat=time;
    statlevel=level;
    return 1;
}
/* close solution status file --------------------------------------------------
* close solution status file
* args   : none
* return : none
*-----------------------------------------------------------------------------*/
extern void rtkclosestat(void)
{
    trace(3,"rtkclosestat:\n");

    if (fp_stat) fclose(fp_stat);
    fp_stat=NULL;
    file_stat[0]='\0';
    statlevel=0;
}
/* Write solution status to buffer -------------------------------------------*/
extern int rtkoutstat(rtk_t *rtk, int level, char *buff)
{
    if (level<=0||rtk->sol.stat==SOLQ_NONE) {
        return 0;
    }

    ssat_t *ssat;
    double pos[3],vel[3],acc[3],vela[3]={0},acca[3]={0},xa[3];
    int week,nf=NF(&rtk->opt);
    char id[8],*p=buff;

    int est=rtk->opt.mode>=PMODE_DGPS;
    int nfreq=est?nf:1;
    double tow=time2gpst(rtk->sol.time,&week);

    if (rtk->opt.mode>=PMODE_PPP_KINEMA) {
        /* Write ppp solution status to buffer */
        p+=pppoutstat(rtk,buff,level);
    } else {
        /* Receiver position */
        if (est) {
            for (int i=0;i<3;i++) xa[i]=i<rtk->na?rtk->xa[i]:0.0;
            p+=sprintf(p,"$POS,%d,%.3f,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",week,tow,
                       rtk->sol.stat,rtk->x[0],rtk->x[1],rtk->x[2],xa[0],xa[1],
                       xa[2]);
        }
        else {
            p+=sprintf(p,"$POS,%d,%.3f,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",week,tow,
                       rtk->sol.stat,rtk->sol.rr[0],rtk->sol.rr[1],rtk->sol.rr[2],
                       0.0,0.0,0.0);
        }
        /* Receiver velocity and acceleration */
        if (est&&rtk->opt.dynamics) {
            ecef2pos(rtk->sol.rr,pos);
            ecef2enu(pos,rtk->x+3,vel);
            ecef2enu(pos,rtk->x+6,acc);
            if (rtk->na>=6) ecef2enu(pos,rtk->xa+3,vela);
            if (rtk->na>=9) ecef2enu(pos,rtk->xa+6,acca);
            p+=sprintf(p,"$VELACC,%d,%.3f,%d,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f\n",
                       week,tow,rtk->sol.stat,vel[0],vel[1],vel[2],acc[0],acc[1],
                       acc[2],vela[0],vela[1],vela[2],acca[0],acca[1],acca[2]);
        }
        else {
            ecef2pos(rtk->sol.rr,pos);
            ecef2enu(pos,rtk->sol.rr+3,vel);
            p+=sprintf(p,"$VELACC,%d,%.3f,%d,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f\n",
                       week,tow,rtk->sol.stat,vel[0],vel[1],vel[2],
                       0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0);
        }
        /* Receiver clocks */
        p+=sprintf(p,"$CLK,%d,%.3f,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                   week,tow,rtk->sol.stat,1,rtk->sol.dtr[0]*1E9,rtk->sol.dtr[1]*1E9,
                   rtk->sol.dtr[2]*1E9,rtk->sol.dtr[3]*1E9,
                   rtk->sol.dtr[4]*1E9,rtk->sol.dtr[5]*1E9);

        /* Ionospheric parameters */
        if (est&&rtk->opt.ionoopt==IONOOPT_EST) {
            for (int i=0;i<MAXSAT;i++) {
                ssat=rtk->ssat+i;
                if (!ssat->vs) continue;
                satno2id(i+1,id);
                int j=II(i+1,&rtk->opt);
                xa[0]=j<rtk->na?rtk->xa[j]:0.0;
                p+=sprintf(p,"$ION,%d,%.3f,%d,%s,%.1f,%.1f,%.4f,%.4f\n",week,tow,
                           rtk->sol.stat,id,ssat->azel[0]*R2D,ssat->azel[1]*R2D,
                           rtk->x[j],xa[0]);
            }
        }
        /* Tropospheric parameters */
        if (est&&(rtk->opt.tropopt>=TROPOPT_EST)) {
            for (int i=0;i<2;i++) {
                int j=IT(i,&rtk->opt);
                xa[0]=j<rtk->na?rtk->xa[j]:0.0;
                p+=sprintf(p,"$TROP,%d,%.3f,%d,%d,%.4f,%.4f\n",week,tow,
                           rtk->sol.stat,i+1,rtk->x[j],xa[0]);
            }
        }
        /* Receiver h/w bias */
        if (est&&rtk->opt.glomodear==GLO_ARMODE_AUTOCAL) {
            for (int i=0;i<nfreq;i++) {
                int j=IL(i,&rtk->opt);
                xa[0]=j<rtk->na?rtk->xa[j]:0.0;
                p+=sprintf(p,"$HWBIAS,%d,%.3f,%d,%d,%.4f,%.4f\n",week,tow,
                           rtk->sol.stat,i+1,rtk->x[j],xa[0]);
            }
        }
        if (level <= 1) return (int)(p-buff);

        /* Write residuals and status */
        for (int i=0;i<MAXSAT;i++) {
            ssat=rtk->ssat+i;
            if (!ssat->vs) continue;
            satno2id(i+1,id);
            for (int j=0;j<nfreq;j++) {
                int k=IB(i+1,j,&rtk->opt);
                p+=sprintf(p,"$SAT,%d,%.3f,%s,%d,%.1f,%.1f,%.4f,%.4f,%d,%.0f,%d,%d,%d,%u,%u,%u,%.2f,%.6f,%.5f\n",
                           week,tow,id,j+1,ssat->azel[0]*R2D,ssat->azel[1]*R2D,
                           ssat->resp[j],ssat->resc[j],ssat->vsat[j],ssat->snr_rover[j],
                           ssat->fix[j],ssat->slip[j]&(LLI_SLIP|LLI_HALFC),ssat->lock[j],ssat->outc[j],
                           ssat->slipc[j],ssat->rejc[j],k<rtk->nx?rtk->x[k]:0,
                           k<rtk->nx?rtk->P[k+k*rtk->nx]:0,ssat->icbias[j]);
            }
        }
    }

    return (int)(p-buff);
}
/* swap solution status file -------------------------------------------------*/
static void swapsolstat(void)
{
    gtime_t time=utc2gpst(timeget());
    char path[1024];

    if ((int)(time2gpst(time     ,NULL)/INT_SWAP_STAT)==
        (int)(time2gpst(time_stat,NULL)/INT_SWAP_STAT)) {
        return;
    }
    time_stat=time;

    if (!reppath(file_stat,path,time,"","")) {
        return;
    }
    if (fp_stat) fclose(fp_stat);

    if (!(fp_stat=fopen(path,"w"))) {
        trace(2,"swapsolstat: file open error path=%s\n",path);
        return;
    }
    trace(3,"swapsolstat: path=%s\n",path);
}
/* output solution status ----------------------------------------------------*/
static void outsolstat(rtk_t *rtk,const nav_t *nav)
{
    (void)nav;
    if (statlevel<=0||!fp_stat||!rtk->sol.stat) return;

    trace(3,"outsolstat:\n");

    /* swap solution status file */
    swapsolstat();

    /* write solution status */
    char buff[MAXSOLMSG+1];
    int n=rtkoutstat(rtk,statlevel,buff);
    buff[n]='\0';
    
    fputs(buff,fp_stat);
}
/* save error message --------------------------------------------------------*/
static void errmsg(rtk_t *rtk, const char *format, ...)
{
    char buff[384],tstr[40];
    int n;
    va_list ap;
    time2str(rtk->sol.time,tstr,2);
    n=sprintf(buff,"%s: ",tstr+11);
    va_start(ap,format);
    n+=vsprintf(buff+n,format,ap);
    va_end(ap);
    n=n<MAXERRMSG-rtk->neb?n:MAXERRMSG-rtk->neb;
    memcpy(rtk->errbuf+rtk->neb,buff,n);
    rtk->neb+=n;
    trace(2,"%s",buff);
}
/* single-differenced observable ---------------------------------------------*/
static double sdobs(const obsd_t *obs, int i, int j, int k)
{
    double pi=(k<NFREQ)?obs[i].L[k]:obs[i].P[k-NFREQ];
    double pj=(k<NFREQ)?obs[j].L[k]:obs[j].P[k-NFREQ];
    return pi==0.0||pj==0.0?0.0:pi-pj;
}
/* single-differenced geometry-free linear combination of phase --------------*/
static double gfobs(const obsd_t *obs, int i, int j, int k, const nav_t *nav)
{
    double freq1,freq2,L1,L2;

    freq1=sat2freq(obs[i].sat,obs[i].code[0],nav);
    freq2=sat2freq(obs[i].sat,obs[i].code[k],nav);
    L1=sdobs(obs,i,j,0);
    L2=sdobs(obs,i,j,k);
    if (freq1==0.0||freq2==0.0||L1==0.0||L2==0.0) return 0.0;
    return L1*CLIGHT/freq1-L2*CLIGHT/freq2;
}
/* single-differenced measurement error variance -----------------------------*/
static double varerr(int sat, int sys, double el_u, double el_r,
                     double snr_rover, double snr_base,
                     double bl, double dt, int f, const prcopt_t *opt, const obsd_t *obs)
{
    (void)sat;
    double a,b,c,d,e;
    double snr_max=opt->err[5];
    double fact;
    double sinel_u=MAX(0.05,sin(el_u)),sinel_r=MAX(0.05,sin(el_r)),var;
    int nf=NF(opt),frq,code;

    frq=f%nf;code=f<nf?0:1;
    /* increase variance for pseudoranges */
    if (code) fact=opt->eratio[frq];
    /* else adjust variance between freqs */
    else fact=opt->eratio[frq]/opt->eratio[0];

    /* adjust variance for constellation */
    switch (sys) {
        case SYS_GPS: fact*=EFACT_GPS;break;
        case SYS_GLO: fact*=EFACT_GLO;break;
        case SYS_GAL: fact*=EFACT_GAL;break;
        case SYS_SBS: fact*=EFACT_SBS;break;
        case SYS_QZS: fact*=EFACT_QZS;break;
        case SYS_CMP: fact*=EFACT_CMP;break;
        case SYS_IRN: fact*=EFACT_IRN;break;
        default:      fact*=EFACT_GPS;break;
    }
    /* adjust variance for config parameters */
    a=fact*opt->err[1];  /* base term */
    b=fact*opt->err[2];  /* el term */
    c=opt->err[3]*bl/1E4; /* baseline term */
    d=CLIGHT*opt->sclkstab*dt; /* clock term */
    /* calculate variance using separate rover and base elevations */
    var=2.0*(a*a+c*c)+b*b*(1.0/sinel_u/sinel_u+1.0/sinel_r/sinel_r)+d*d;
    if (opt->err[6]>0) {  /* add SNR term */
        e=fact*opt->err[6];
        var+=e*e*(pow(10,0.1*MAX(snr_max-snr_rover,0))+
                  pow(10,0.1*MAX(snr_max-snr_base, 0)));
    }
    if (opt->err[7]>0.0) {   /* add rcvr stdevs term */
        if (code) var+=SQR(opt->err[7]*obs->Pstd[frq]);
        else var+=SQR(opt->err[7]*obs->Lstd[frq]*0.2);
    }

    var*=(opt->ionoopt==IONOOPT_IFLC)?SQR(3.0):1.0;
    return var;
}
/* baseline length -----------------------------------------------------------*/
static double baseline(const double *ru, const double *rb, double *dr)
{
    int i;
    for (i=0;i<3;i++) dr[i]=ru[i]-rb[i];
    return norm(dr,3);
}
/* initialize state and covariance -------------------------------------------*/
static inline void initx(rtk_t *rtk, double xi, double var, int i)
{
    int j;
    rtk->x[i]=xi;
    for (j=0;j<rtk->nx;j++) rtk->P[i+j*rtk->nx]=0.0;
    for (j=0;j<rtk->nx;j++) rtk->P[j+i*rtk->nx]=0.0;
    rtk->P[i+i*rtk->nx]=var;
}
/* select common satellites between rover and reference station --------------*/
static int selsat(const obsd_t *obs, double *azel, int nu, int nr,
                  const prcopt_t *opt, int *sat, int *iu, int *ir)
{
    int i,j,k=0;

    trace(3,"selsat  : nu=%d nr=%d\n",nu,nr);

    for (i=0,j=nu;i<nu&&j<nu+nr;i++,j++) {
        if      (obs[i].sat<obs[j].sat) j--;
        else if (obs[i].sat>obs[j].sat) i--;
        else if (azel[1+j*2]>=opt->elmin) { /* elevation at base station */
            sat[k]=obs[i].sat; iu[k]=i; ir[k++]=j;
            trace(4,"(%2d) sat=%3d iu=%2d ir=%2d\n",k-1,obs[i].sat,i,j);
        }
    }
    return k;
}
/* temporal update of position/velocity/acceleration -------------------------*/
static void udpos(rtk_t *rtk, double tt)
{
    double *F,*P,*FP,*x,*xp,pos[3],Q[9]={0},Qv[9],var=0.0;
    int i,j,*ix,nx;

    trace(3,"udpos   : tt=%.3f\n",tt);

    /* fixed mode */
    if (rtk->opt.mode==PMODE_FIXED) {
        for (i=0;i<3;i++) initx(rtk,rtk->opt.ru[i],VAR_POS_FIX,i);
        return;
    }
    /* initialize position for first epoch */
    if (norm(rtk->x, 3) <= RE_WGS84 / 2) {
        trace(3,"rr_init=");tracemat(3,rtk->sol.rr,1,6,15,6);
        for (i=0;i<3;i++) initx(rtk,rtk->sol.rr[i],VAR_POS,i);
        if (rtk->opt.dynamics) {
            for (i=3;i<6;i++) initx(rtk,rtk->sol.rr[i],VAR_VEL,i);
            for (i=6;i<9;i++) initx(rtk,1E-6,VAR_ACC,i);
        }
    }
    /* static mode */
    if (rtk->opt.mode==PMODE_STATIC||rtk->opt.mode==PMODE_STATIC_START) return;

    /* kinematic mode without dynamics */
    if (!rtk->opt.dynamics) {
        for (i=0;i<3;i++) initx(rtk,rtk->sol.rr[i],VAR_POS,i);
        return;
    }
    /* check variance of estimated position */
    for (i=0;i<3;i++) var+=rtk->P[i+i*rtk->nx];
    var/=3.0;

    if (var>VAR_POS) {
        /* reset position with large variance */
        for (i=0;i<3;i++) initx(rtk,rtk->sol.rr[i],VAR_POS,i);
        for (i=3;i<6;i++) initx(rtk,rtk->sol.rr[i],VAR_VEL,i);
        for (i=6;i<9;i++) initx(rtk,1E-6,VAR_ACC,i);
        trace(2,"reset rtk position due to large variance: var=%.3f\n",var);
        return;
    }
    /* generate valid state index */
    ix=imat(rtk->nx,1);
    for (i=nx=0;i<rtk->nx;i++) {
         /*    TODO:  The b34 code causes issues so use b33 code for now */
        if (i<9||(rtk->x[i]!=0.0&&rtk->P[i+i*rtk->nx]>0.0)) ix[nx++]=i;
    }
    /* state transition of position/velocity/acceleration */
    F=eye(nx); P=mat(nx,nx); FP=mat(nx,nx); x=mat(nx,1); xp=mat(nx,1);

    for (i=0;i<6;i++) {
        F[i+(i+3)*nx]=tt;
    }
    /* include accel terms if filter is converged */
    if (var<rtk->opt.thresar[1]) {
        for (i=0;i<3;i++) {
            F[i+(i+6)*nx]=(tt>=0?1:-1)*SQR(tt)/2.0;
        }
    }
    else trace(3,"pos var too high for accel term: %.4f\n", var);
    for (i=0;i<nx;i++) {
        x[i]=rtk->x[ix[i]];
        for (j=0;j<nx;j++) {
            P[i+j*nx]=rtk->P[ix[i]+ix[j]*rtk->nx];
        }
    }
    /* x=F*x, P=F*P*F' */
    matmul("NN",nx,1,nx,F,x,xp);
    matmul("NN",nx,nx,nx,F,P,FP);
    matmul("NT",nx,nx,nx,FP,F,P);
    
    for (i=0;i<nx;i++) {
        rtk->x[ix[i]]=xp[i];
        for (j=0;j<nx;j++) {
            rtk->P[ix[i]+ix[j]*rtk->nx]=P[i+j*nx];
        }
    }
    /* process noise added to only acceleration  P=P+Q */
    Q[0]=Q[4]=SQR(rtk->opt.prn[3])*fabs(tt);
    Q[8]=SQR(rtk->opt.prn[4])*fabs(tt);
    ecef2pos(rtk->x,pos);
    covecef(pos,Q,Qv);
    for (i=0;i<3;i++) for (j=0;j<3;j++) {
        rtk->P[i+6+(j+6)*rtk->nx]+=Qv[i+j*3];
    }
    free(ix); free(F); free(P); free(FP); free(x); free(xp);
}
/* temporal update of ionospheric parameters ---------------------------------*/
static void udion(rtk_t *rtk, double tt, double bl, const int *sat, int ns,
                  const double *el_base)
{
    double el,fact;
    int i,j;

    trace(3,"udion   : tt=%.3f bl=%.0f ns=%d\n",tt,bl,ns);

    /* reset ionospheric delays for sats with long outages */
    for (i=1;i<=MAXSAT;i++) {
        j=II(i,&rtk->opt);
        if (rtk->x[j]!=0.0&&
            rtk->ssat[i-1].outc[0]>GAP_RESION&&rtk->ssat[i-1].outc[1]>GAP_RESION)
            rtk->x[j]=0.0;
    }
    for (i=0;i<ns;i++) {
        j=II(sat[i],&rtk->opt);

        if (rtk->x[j]==0.0) {
            /* initialize ionospheric delay state */
            initx(rtk,1E-6,SQR(rtk->opt.std[1]*bl/1E4),j);
        }
        else {
            /* elevation dependent factor of process noise (use lower of rover/base) */
            el=rtk->ssat[sat[i]-1].azel[1];
            if (el_base&&el_base[sat[i]-1]>-PI&&el_base[sat[i]-1]<el)
                el=el_base[sat[i]-1];
            fact=cos(el);
            rtk->P[j+j*rtk->nx]+=SQR(rtk->opt.prn[1]*bl/1E4*fact)*fabs(tt);
        }
    }
}
/* temporal update of tropospheric parameters --------------------------------*/
static void udtrop(rtk_t *rtk, double tt, double bl)
{
    (void)bl;
    int i,j,k;

    trace(3,"udtrop  : tt=%.3f\n",tt);

    for (i=0;i<2;i++) {
        j=IT(i,&rtk->opt);

        if (rtk->x[j]==0.0) {
            initx(rtk,INIT_ZWD,SQR(rtk->opt.std[2]),j); /* initial zwd */

            if (rtk->opt.tropopt>=TROPOPT_ESTG) {
                for (k=0;k<2;k++) initx(rtk,1E-6,VAR_GRA,++j);
            }
        }
        else {
            rtk->P[j+j*rtk->nx]+=SQR(rtk->opt.prn[2])*fabs(tt);

            if (rtk->opt.tropopt>=TROPOPT_ESTG) {
                for (k=0;k<2;k++) {
                    rtk->P[++j*(1+rtk->nx)]+=SQR(rtk->opt.prn[2]*0.3)*fabs(tt);
                }
            }
        }
    }
}
/* temporal update of receiver h/w biases ------------------------------------*/
static void udrcvbias(rtk_t *rtk, double tt)
{
    int i,j;

    trace(3,"udrcvbias: tt=%.3f\n",tt);

    for (i=0;i<NFREQGLO;i++) {
        j=IL(i,&rtk->opt);

        if (rtk->x[j]==0.0) {
            /* add small offset to avoid initializing with zero */
            initx(rtk,rtk->opt.thresar[2]+1e-6,rtk->opt.thresar[3],j);
        }
        /* hold to fixed solution */
        else if (rtk->nfix>=rtk->opt.minfix) {
            initx(rtk,rtk->xa[j],rtk->Pa[j+j*rtk->na],j);
        }
        else {
            rtk->P[j+j*rtk->nx]+=SQR(rtk->opt.thresar[4])*fabs(tt);
        }
    }
}
// Detect a change in the observation code for a given frequency index.
// Only one bias per frequency index per satellite is supported, so if the
// observation code changes then consider it a slip.
static void detslp_code(rtk_t *rtk, const obsd_t *obs, int i, int rcv) {
  int sat = obs[i].sat;
  int nf = rtk->opt.nf;
  if (nf > NFREQ) nf = NFREQ; // Quieten compiler warnings on slip[] write.
  for (int f = 0; f < nf; f++) {
    int code = obs[i].code[f];
    if (code == CODE_NONE) continue;
    int ccode = rtk->ssat[sat - 1].code[f][rcv - 1];
    if (code != ccode) {
      rtk->ssat[sat - 1].code[f][rcv - 1] = code;
      // Skip flagging a slip and emitting a message when initializing.
      if (ccode != CODE_NONE) {
        rtk->ssat[sat - 1].slip[f] |= LLI_SLIP;
        errmsg(rtk, "slip detected, code change (sat=%3d rcv=%d F=%d code=%2d %2s to %2d %2s)\n", sat,
               rcv, f, ccode, code2obs(ccode), code, code2obs(code));
      }
    }
  }
}
/* detect cycle slip by LLI --------------------------------------------------*/
static void detslp_ll(rtk_t *rtk, const obsd_t *obs, int i, int rcv)
{
    uint32_t slip,LLI;
    int f,sat=obs[i].sat;

    trace(4,"detslp_ll: i=%d rcv=%d\n",i,rcv);

    for (f=0;f<rtk->opt.nf;f++) {

        if ((obs[i].L[f]==0.0&&obs[i].LLI[f]==0)||
            fabs(timediff(obs[i].time,rtk->ssat[sat-1].pt[rcv-1][f]))<DTTOL) {
            continue;
        }
        /* restore previous LLI */
        if (rcv==1) LLI=getbitu(&rtk->ssat[sat-1].slip[f],0,2); /* rover */
        else        LLI=getbitu(&rtk->ssat[sat-1].slip[f],2,2); /* base  */

        /* detect slip by cycle slip flag in LLI */
        if (rtk->tt>=0.0) { /* forward */
            if (obs[i].LLI[f]&LLI_SLIP) {
                errmsg(rtk,"slip detected forward (sat=%2d rcv=%d F=%d LLI=%x)\n",
                       sat,rcv,f+1,obs[i].LLI[f]);
            }
            slip=obs[i].LLI[f];
        }
        else { /* backward */
            if (LLI&LLI_SLIP) {
                errmsg(rtk,"slip detected backward (sat=%2d rcv=%d F=%d LLI=%x)\n",
                       sat,rcv,f+1,LLI);
            }
            slip=LLI;
        }
        /* detect slip by parity unknown flag transition in LLI */
        if (((LLI&LLI_HALFC)&&!(obs[i].LLI[f]&LLI_HALFC))||
            (!(LLI&LLI_HALFC)&&(obs[i].LLI[f]&LLI_HALFC))) {
            errmsg(rtk,"slip detected half-cyc (sat=%2d rcv=%d F=%d LLI=%x->%x)\n",
                   sat,rcv,f+1,LLI,obs[i].LLI[f]);
            slip|=LLI_SLIP;
        }
        /* save current LLI */
        if (rcv==1) setbitu(&rtk->ssat[sat-1].slip[f],0,2,obs[i].LLI[f]);
        else        setbitu(&rtk->ssat[sat-1].slip[f],2,2,obs[i].LLI[f]);

        /* save slip and half-cycle valid flag */
        rtk->ssat[sat-1].slip[f]|=(uint8_t)slip;
        rtk->ssat[sat-1].half[f]=(obs[i].LLI[f]&LLI_HALFC)?0:1;
    }
}
static int iflc_sat_f2(const prcopt_t *opt, int sat);
static int iflc_sat_faux(const prcopt_t *opt, int sat);
/* detect cycle slip by geometry free phase jump -----------------------------*/
static void detslp_gf(rtk_t *rtk, const obsd_t *obs, int i, int j,
                           const nav_t *nav)
{
    int k,sat=obs[i].sat;
    double gf0,gf1;

    trace(4,"detslp_gf: i=%d j=%d\n",i,j);

    /* skip check if slip already detected or check disabled*/
    if (rtk->opt.thresslip==0) return;
    if (rtk->opt.ionoopt==IONOOPT_IFLC) {
        int f2=iflc_sat_f2(&rtk->opt,sat),faux=iflc_sat_faux(&rtk->opt,sat);
        if ((rtk->ssat[sat-1].slip[0]&LLI_SLIP)||
            (rtk->ssat[sat-1].slip[f2]&LLI_SLIP)||
            (faux>0&&(rtk->ssat[sat-1].slip[faux]&LLI_SLIP))) return;
    }
    else {
        for (k=0;k<rtk->opt.nf;k++)
            if (rtk->ssat[sat-1].slip[k]&LLI_SLIP) return;
    }

    for (k=1;k<rtk->opt.nf;k++) {
        int f2=iflc_sat_f2(&rtk->opt,sat),faux=iflc_sat_faux(&rtk->opt,sat);
        if (rtk->opt.ionoopt==IONOOPT_IFLC&&k!=f2&&k!=faux) continue;
        /* calc SD geomotry free LC of phase between freq0 and freqk */
        if ((gf1=gfobs(obs,i,j,k,nav))==0.0) continue;

        gf0=rtk->ssat[sat-1].gf[k-1];    /* retrieve previous gf */
        rtk->ssat[sat-1].gf[k-1]=gf1;    /* save current gf for next epoch */

        if (gf0!=0.0&&fabs(gf1-gf0)>rtk->opt.thresslip) {
            if (rtk->opt.ionoopt==IONOOPT_IFLC&&k!=f2) {
                /* Auxiliary frequency (e.g. L5/E5a/B2a) jump only resets EWL, not primary IF bias. */
                rtk->ssat[sat-1].slip[k]|=LLI_SLIP;
            }
            else {
                rtk->ssat[sat-1].slip[0]|=LLI_SLIP;
                rtk->ssat[sat-1].slip[k]|=LLI_SLIP;
            }
            errmsg(rtk,"slip detected GF jump (sat=%2d L1-L%d dGF=%.3f)\n",
                sat,k+1,gf0-gf1);
        }
    }
}
static int cmpdop(const void *dop1, const void *dop2) {
  double d1 = *(const double *)dop1;
  double d2 = *(const double *)dop2;
  return (d1 > d2) - (d1 < d2);
}
/* detect cycle slip by doppler and phase difference -------------------------*/
static void detslp_dop(rtk_t *rtk, const obsd_t *obs, const int *ix, int ns,
                       int rcv, const nav_t *nav)
{
    int i,ii,f,sat,ndop=0,nf=rtk->opt.nf;
    double dph,dpt,lam,med_dop;
    double dopdif[MAXSAT][NFREQ], tt[MAXSAT][NFREQ];
    double doplist[MAXSAT*NFREQ];

    trace(4,"detslp_dop: rcv=%d\n", rcv);
    
    if (rtk->opt.thresdop<=0) return;  /* skip test if doppler thresh <= 0 */

    /* calculate phase-doppler differences in m/s for all sats and freqs */
        for (i=0;i<ns;i++) {
        ii = ix[i];
        sat=obs[ii].sat;

        for (f=0;f<nf;f++) {
            dopdif[i][f]=0.0;
            tt[i][f]=0.0;
            if (obs[ii].L[f]==0.0||obs[ii].D[f]==0.0||
                rtk->ssat[sat-1].ph[rcv-1][f]==0.0) continue;

            tt[i][f]=timediff(obs[ii].time,
                              rtk->ssat[sat-1].pt[rcv-1][f]);

            if (fabs(tt[i][f])<DTTOL) continue;

            double freq;
            freq=sat2freq(sat,obs[ii].code[f],nav);
            if (freq<=0.0) continue;
            lam=CLIGHT/freq;

            /* phase rate and current doppler in cycles/s */
            dph=(obs[ii].L[f]-
                 rtk->ssat[sat-1].ph[rcv-1][f])/tt[i][f];
            dpt=-obs[ii].D[f];

            /* convert to m/s for consistent scaling across frequencies */
            dopdif[i][f]=(dph-dpt)*lam;
            doplist[ndop++]=dopdif[i][f];
            }
        }
    if (ndop==0) return;

    /* median common range-rate error */
    qsort(doplist, ndop, sizeof(double), cmpdop);
    /* calc median doppler diff, most likely due to clock error */
    med_dop=ndop%2?doplist[ndop/2]:
                       (doplist[ndop/2-1]+doplist[ndop/2])/2.0;

    /* set slip if corrected phase-doppler rate exceeds threshold */
    for (i=0;i<ns;i++) {
        sat=obs[ix[i]].sat;

        for (f=0;f<nf;f++) {
            if (tt[i][f]==0.0) continue;
            if (fabs(dopdif[i][f]-med_dop)>rtk->opt.thresdop) {
                rtk->ssat[sat-1].slip[f]|=LLI_SLIP;
                
                errmsg(rtk,"slip detected doppler (sat=%2d rcv=%d dL%d=%.3f off=%.3f tt=%.2f)\n",
                   sat,rcv,f+1,dopdif[i][f]-med_dop,med_dop,tt[i][f]);
            }
        }
    }
}
/* Relative IFLC secondary frequency index (non-BDS keeps slot 1 = L2/E5b;
 * BDS selects B3I (slot 3) when nf>=4, else B2I/B2b (slot 1), else B2a (slot 2)
 * via per-satellite state populated in mw3_prepare_if125 before zdres). */
static inline int iflc_f2(const prcopt_t *opt, int sys)
{
    (void)opt; (void)sys;
    return 1;
}
/* Relative IFLC MW history is independent of the instantaneous IF state.
 * epoch[0,1,2]: last rover, first rover, last base obs (WL).
 * epoch[3]: last rover obs (triple-frequency EWL between L2 and L5).
 * n[0]: WL count, n[1]: EWL count, n[2]: WL mode (0=unset, 2=2f, 3=3f).
 * LC[0,1,2,3]: mean WL cycles, f1, f_if, mean modeled WL sample variance.
 * LCv[0]: WL Welford M2.
 * LCv[1,2,3]: EWL Welford M2, mean EWL cycles, mean modeled EWL sample var. */
static void reset_mw(ambc_t *a)
{
    memset(a,0,sizeof(*a));
}
static void reset_mw_wl(ambc_t *a)
{
    a->epoch[0].time=0; a->epoch[0].sec=0.0;
    a->epoch[1].time=0; a->epoch[1].sec=0.0;
    a->epoch[2].time=0; a->epoch[2].sec=0.0;
    a->n[0]=0; a->n[2]=0;
    a->LC[0]=0.0; a->LC[3]=0.0; a->LCv[0]=0.0;
}
static void reset_mw_ewl(ambc_t *a)
{
    a->epoch[3].time=0; a->epoch[3].sec=0.0;
    a->n[1]=0;
    a->LCv[1]=0.0; a->LCv[2]=0.0; a->LCv[3]=0.0;
}
/* Canonical equal-variance 3-freq ionosphere-free code weights for MW WL(f1,f_if).
 * Frequencies are scaled to GHz for numerical conditioning; weights depend only on
 * (f1, f_if, f_aux) so double-differencing cancels receiver DCBs exactly. */
static int mw3_weights(double f1, double f_if, double f_aux, double w[3], double *var_scale)
{
    double g[3]={f1*1E-9,f_if*1E-9,f_aux*1E-9},a[3],s1=0.0,s2=0.0,det,r0=1.0,r1,l0,l1;
    double w2_0,w2_1,den;
    int k;
    for (k=0;k<3;k++) {
        if (!(g[k]>0.0)||!isfinite(g[k])) return 0;
        a[k]=1.0/(g[k]*g[k]);
        s1+=a[k];
        s2+=a[k]*a[k];
    }
    if (fabs(f1-f_if)<1.0||fabs(f1-f_aux)<1.0||fabs(f_if-f_aux)<1.0) return 0;
    det=3.0*s2-s1*s1;
    if (!(det>1E-12)||!isfinite(det)) return 0;
    r1=1.0/(g[0]*g[1]);
    l0=(s2*r0-s1*r1)/det;
    l1=(-s1*r0+3.0*r1)/det;
    for (k=0;k<3;k++) {
        w[k]=l0+l1*a[k];
        if (!isfinite(w[k])) return 0;
    }
    w2_0=f1/(f1+f_if);
    w2_1=f_if/(f1+f_if);
    den=w2_0*w2_0+w2_1*w2_1;
    if (!(den>0.0)||!isfinite(den)) return 0;
    if (var_scale) *var_scale=(w[0]*w[0]+w[1]*w[1]+w[2]*w[2])/den;
    return 1;
}
static double mw_meanvar(const ambc_t *a)
{
    double span,neff,v,vfloor;
    if (a->n[0]<10||a->epoch[0].time==0||a->epoch[1].time==0||
        !isfinite(a->LCv[0])||a->LCv[0]<0.0||!isfinite(a->LC[3])||a->LC[3]<0.0) return -1.0;
    span=fabs(timediff(a->epoch[0],a->epoch[1]));
    if (span<120.0) return -1.0;
    /* Do not treat high-rate, correlated code multipath as independent data. */
    neff=MIN(a->n[0],1.0+span/30.0);
    vfloor=a->n[2]==3?SQR(0.25)*0.82:SQR(0.25);
    v=MAX(a->LCv[0]/(a->n[0]-1),MAX(a->LC[3],vfloor));
    return isfinite(v)&&v>=0.0?v/neff+SQR(0.05):-1.0;
}
static double mw_ewl_meanvar(const ambc_t *a)
{
    double neff,v;
    if (a->n[1]<5||a->epoch[3].time==0||
        !isfinite(a->LCv[1])||a->LCv[1]<0.0||!isfinite(a->LCv[2])||
        !isfinite(a->LCv[3])||a->LCv[3]<0.0) return -1.0;
    neff=MIN((double)a->n[1],5.0);
    v=MAX(a->LCv[1]/(a->n[1]-1),MAX(a->LCv[3],SQR(0.05)));
    return isfinite(v)&&v>=0.0?v/neff+SQR(0.02):-1.0;
}
/* Thread-local triple-frequency GFIF phase-closure and signal-code state.
 * Kept outside ambc_t/ssat_t to preserve RTKLIB struct ABI. */
typedef struct {
    const rtk_t *rtk;
    int epoch;
    int dir;
    gtime_t last_t;
    gtime_t gfif_t[MAXSAT];
    double gfif[MAXSAT];
    uint8_t gfif_ok[MAXSAT];
    uint8_t gfif_code_u[MAXSAT][3];
    uint8_t gfif_code_r[MAXSAT][3];
    uint8_t code_u[MAXSAT][3];
    uint8_t code_r[MAXSAT][3];
    uint8_t code_ok[MAXSAT];
    uint8_t if125_ep[MAXSAT];
    uint8_t if_mode[MAXSAT];
    uint8_t if_f2_ep[MAXSAT];
    uint8_t if_faux_ep[MAXSAT];
    uint8_t if_f2[MAXSAT];
    uint8_t if_faux[MAXSAT];
    double if_f3[MAXSAT];
} mw3_state_t;

static THREADLOCAL mw3_state_t g_mw3 = {0};

static void mw3_reset_wl_codes(int s)
{
    g_mw3.code_ok[s]=0;
    memset(g_mw3.code_u[s],0,3);
    memset(g_mw3.code_r[s],0,3);
}
static void mw3_reset_gfif(int s)
{
    g_mw3.gfif_ok[s]=0;
    g_mw3.gfif[s]=0.0;
    g_mw3.gfif_t[s].time=0; g_mw3.gfif_t[s].sec=0.0;
    memset(g_mw3.gfif_code_u[s],0,3);
    memset(g_mw3.gfif_code_r[s],0,3);
}
static void mw3_reset_sat(int s)
{
    mw3_reset_wl_codes(s);
    mw3_reset_gfif(s);
}
static void mw3_sync_epoch(const rtk_t *rtk, gtime_t t);
static int iflc_sat_f2(const prcopt_t *opt, int sat)
{
    if (opt->ionoopt==IONOOPT_IFLC&&opt->nf>=3&&sat>=1&&sat<=MAXSAT&&
        g_mw3.if_f2_ep[sat-1]>0) return g_mw3.if_f2_ep[sat-1];
    return 1;
}
static int iflc_sat_faux(const prcopt_t *opt, int sat)
{
    if (opt->ionoopt==IONOOPT_IFLC&&opt->nf>=3&&sat>=1&&sat<=MAXSAT&&
        g_mw3.if_f2_ep[sat-1]>0) return g_mw3.if_faux_ep[sat-1];
    return 0;
}
static int mw3_pair_valid(int sat, const obsd_t *u, const obsd_t *r, int k,
                          double f1, double f1b, const nav_t *nav)
{
    double fk,fkb;
    if (k<=0||k>=NFREQ) return 0;
    if (u->L[k]==0.0||r->L[k]==0.0||u->P[k]==0.0||r->P[k]==0.0) return 0;
    fk=sat2freq(sat,u->code[k],nav);
    fkb=sat2freq(sat,r->code[k],nav);
    if (fk<=0.0||fkb<=0.0||fabs(fk-fkb)>=1.0||fabs(fk-f1)<1.0||fabs(fk-f1b)<1.0) return 0;
    return 1;
}
static int mw3_has_l5_cal(const pcv_t *pcvr, int sys, int f2, int faux)
{
    /* rtkcmn.c loads receiver ANTEX PCO/NOAZI for GPS, Galileo, and BeiDou. */
    if (sys==SYS_GAL) return (pcvr->has_gal[2]&1)?1:0;
    if (sys==SYS_GPS) return (pcvr->off[2][0]!=0.0||pcvr->off[2][1]!=0.0||pcvr->off[2][2]!=0.0)?1:0;
    if (sys==SYS_CMP) {
        return (f2>0&&f2<NFREQ&&faux>0&&faux<NFREQ&&
                (pcvr->has_bds[0]&1)&&(pcvr->has_bds[f2]&1)&&(pcvr->has_bds[faux]&1))?1:0;
    }
    return 0;
}
static int mw3_if125_coeffs(double f1, double f2, double f3, double a[3],
                            double *lam_nl, double *alpha_wl, double *alpha_ewl);
/* Analytical IFLC noise variance ratio relative to varerr()'s SQR(3.0)=9.0
 * for BeiDou (B1I/B3I=1.383, B1I/B2b=0.933, B1I/B2a=0.787,
 * B1I/B3I/B2a=0.786, B1I/B3I/B2b=0.912); GPS/GAL keep their baseline factors
 * (1.0 for IF_12, 0.72 for IF_125) bit-for-bit unchanged. */
static double mw3_iflc_var_scale(const prcopt_t *opt, const rtk_t *rtk, int sat,
                                 const nav_t *nav, const obsd_t *obs)
{
    int s=sat-1,f2,faux;
    double f1,fr2,fr3,C1,C2,a[3],sc;
    if (s<0||s>=MAXSAT||opt->ionoopt!=IONOOPT_IFLC) return 1.0;
    if (rtk->ssat[s].sys!=SYS_CMP) {
        return (opt->nf>=3&&g_mw3.if125_ep[s])?0.72:1.0;
    }
    f2=iflc_sat_f2(opt,sat);
    f1=sat2freq(sat,obs->code[0],nav);
    fr2=sat2freq(sat,obs->code[f2],nav);
    if (f1<=0.0||fr2<=0.0||fabs(f1-fr2)<1.0) return 1.0;
    if (opt->nf>=3&&g_mw3.if125_ep[s]) {
        faux=iflc_sat_faux(opt,sat);
        fr3=faux>0?sat2freq(sat,obs->code[faux],nav):0.0;
        if (faux>0&&fr3>0.0&&mw3_if125_coeffs(f1,fr2,fr3,a,NULL,NULL,NULL))
            sc=(a[0]*a[0]+a[1]*a[1]+a[2]*a[2])/9.0;
        else
            sc=0.79;
    }
    else {
        C1=SQR(f1)/(SQR(f1)-SQR(fr2));
        C2=-SQR(fr2)/(SQR(f1)-SQR(fr2));
        sc=(C1*C1+C2*C2)/9.0;
    }
    if (!isfinite(sc)||sc<0.5) sc=0.5;
    if (sc>2.5) sc=2.5;
    return sc;
}
/* Minimum-variance triple-frequency ionosphere-free phase coefficients (a0,a1,a2)
 * for (f1,f2,f3) plus ambiguity decomposition:
 *   B_125 = lam_nl*N1 + alpha_wl*(N1-N2) + alpha_ewl*(N2-N3). */
static int mw3_if125_coeffs(double f1, double f2, double f3, double a[3],
                            double *lam_nl, double *alpha_wl, double *alpha_ewl)
{
    double g[3]={f1*1E-9,f2*1E-9,f3*1E-9},b[3],s1=0.0,s2=0.0,det,l0,l1;
    int k;
    if (fabs(f1-f2)<1.0||fabs(f1-f3)<1.0||fabs(f2-f3)<1.0) return 0;
    for (k=0;k<3;k++) {
        if (!(g[k]>0.0)||!isfinite(g[k])) return 0;
        b[k]=1.0/(g[k]*g[k]);
        s1+=b[k];
        s2+=b[k]*b[k];
    }
    det=3.0*s2-s1*s1;
    if (!(det>1E-12)||!isfinite(det)) return 0;
    l0=s2/det;
    l1=-s1/det;
    for (k=0;k<3;k++) {
        a[k]=l0+l1*b[k];
        if (!isfinite(a[k])) return 0;
    }
    if (lam_nl)    *lam_nl   =CLIGHT*(a[0]/f1+a[1]/f2+a[2]/f3);
    if (alpha_wl)  *alpha_wl =-CLIGHT*(a[1]/f2+a[2]/f3);
    if (alpha_ewl) *alpha_ewl=-CLIGHT*(a[2]/f3);
    return 1;
}
/* Decide per-satellite IFLC pair (f2, faux) and IF_125 vs IF_12 consistently for
 * both base and rover before zdres(base) runs. Never switch f2/if_mode mid-arc. */
static void mw3_prepare_if125(const rtk_t *rtk, const obsd_t *obs, int nu, int nr,
                              const nav_t *nav)
{
    const prcopt_t *opt=&rtk->opt;
    int i,j;
    memset(g_mw3.if125_ep,0,sizeof(g_mw3.if125_ep));
    memset(g_mw3.if_f2_ep,0,sizeof(g_mw3.if_f2_ep));
    memset(g_mw3.if_faux_ep,0,sizeof(g_mw3.if_faux_ep));
    if (opt->ionoopt!=IONOOPT_IFLC||opt->nf<3) return;
    mw3_sync_epoch(rtk,nu>0?obs[0].time:rtk->sol.time);
    for (i=0;i<MAXSAT;i++) {
        if (rtk->x[IB(i+1,0,opt)]==0.0) {
            g_mw3.if_mode[i]=0; g_mw3.if_f3[i]=0.0;
            g_mw3.if_f2[i]=0; g_mw3.if_faux[i]=0;
        }
        else {
            if (g_mw3.if_f2[i]>0) {
                g_mw3.if_f2_ep[i]=g_mw3.if_f2[i];
                g_mw3.if_faux_ep[i]=g_mw3.if_faux[i];
            }
            if (g_mw3.if_mode[i]==3) g_mw3.if125_ep[i]=1;
        }
    }
    for (i=0,j=nu;i<nu&&j<nu+nr;i++,j++) {
        int sat,s,sys,f2,faux;
        double f1,fr2,fr3,f1b,f2b,f3b,a[3];
        if      (obs[i].sat<obs[j].sat) { j--; continue; }
        else if (obs[i].sat>obs[j].sat) { i--; continue; }
        sat=obs[i].sat; s=sat-1;
        if (s<0||s>=MAXSAT) continue;
        sys=satsys(sat,NULL);
        f1 =sat2freq(sat,obs[i].code[0],nav);
        f1b=sat2freq(sat,obs[j].code[0],nav);
        if (sys==SYS_CMP) {
            if (g_mw3.if_f2_ep[s]>0) {
                f2=g_mw3.if_f2_ep[s];
                faux=g_mw3.if_faux_ep[s];
            }
            else {
                /* Prefer B1I/B3I (slot 3, official MGEX clock pair, common across
                 * BDS-2 & BDS-3); fall back to B2I/B2b (slot 1) then B2a (slot 2). */
                f2=0; faux=0;
                if (f1>0.0&&f1b>0.0&&fabs(f1-f1b)<1.0) {
                    static const int f2_cands[3]={3,1,2};
                    for (int ci=0;ci<3;ci++) {
                        int c=f2_cands[ci];
                        if (c>=opt->nf) continue;
                        if (mw3_pair_valid(sat,&obs[i],&obs[j],c,f1,f1b,nav)) { f2=c; break; }
                    }
                    if (f2>0) {
                        int aux_cands[2]={0,0},na=0;
                        if      (f2==3) { aux_cands[na++]=2; aux_cands[na++]=1; }
                        else if (f2==1) { aux_cands[na++]=2; }
                        else if (f2==2) { aux_cands[na++]=1; }
                        fr2=sat2freq(sat,obs[i].code[f2],nav);
                        for (int ai=0;ai<na;ai++) {
                            int ac=aux_cands[ai];
                            if (ac>=opt->nf) continue;
                            if (mw3_pair_valid(sat,&obs[i],&obs[j],ac,f1,f1b,nav)&&
                                fabs(sat2freq(sat,obs[i].code[ac],nav)-fr2)>=1.0) {
                                faux=ac; break;
                            }
                        }
                    }
                }
                if (f2==0) continue;
                g_mw3.if_f2_ep[s]=(uint8_t)f2;
                g_mw3.if_faux_ep[s]=(uint8_t)faux;
            }
        }
        else {
            f2=1; faux=(opt->nf>=3&&sys!=SYS_GLO)?2:0;
            g_mw3.if_f2_ep[s]=1;
            g_mw3.if_faux_ep[s]=(uint8_t)faux;
        }
        if (!opt->posopt[1]||g_mw3.if_mode[s]!=0||faux<=0) continue;
        if (sys!=SYS_GPS&&sys!=SYS_GAL&&sys!=SYS_CMP) continue;
        if (!mw3_has_l5_cal(&opt->pcvr[0],sys,f2,faux)||!mw3_has_l5_cal(&opt->pcvr[1],sys,f2,faux)) continue;
        if (obs[i].L[0]==0.0||obs[i].L[f2]==0.0||obs[i].L[faux]==0.0||
            obs[j].L[0]==0.0||obs[j].L[f2]==0.0||obs[j].L[faux]==0.0||
            obs[i].P[0]==0.0||obs[i].P[f2]==0.0||obs[i].P[faux]==0.0||
            obs[j].P[0]==0.0||obs[j].P[f2]==0.0||obs[j].P[faux]==0.0) continue;
        fr2=sat2freq(sat,obs[i].code[f2],nav);
        fr3=sat2freq(sat,obs[i].code[faux],nav);
        f2b=sat2freq(sat,obs[j].code[f2],nav);
        f3b=sat2freq(sat,obs[j].code[faux],nav);
        if (f1<=0.0||fr2<=0.0||fr3<=0.0||
            fabs(f1-f1b)>=1.0||fabs(fr2-f2b)>=1.0||fabs(fr3-f3b)>=1.0) continue;
        if (!mw3_if125_coeffs(f1,fr2,fr3,a,NULL,NULL,NULL)) continue;
        g_mw3.if125_ep[s]=1;
    }
}
static void mw3_sync_epoch(const rtk_t *rtk, gtime_t t)
{
    double dt;
    int dir=0;
    if (rtk!=g_mw3.rtk||rtk->epoch<g_mw3.epoch) {
        memset(&g_mw3,0,sizeof(g_mw3));
        g_mw3.rtk=rtk;
        g_mw3.epoch=rtk->epoch;
        g_mw3.last_t=t;
        return;
    }
    if (g_mw3.last_t.time!=0) {
        dt=timediff(t,g_mw3.last_t);
        if (dt>DTTOL) dir=1;
        else if (dt<-DTTOL) dir=-1;
        if (dir!=0&&g_mw3.dir!=0&&dir!=g_mw3.dir) {
            memset(&g_mw3,0,sizeof(g_mw3));
            g_mw3.rtk=rtk;
        }
        if (dir!=0) g_mw3.dir=dir;
    }
    g_mw3.epoch=rtk->epoch;
    g_mw3.last_t=t;
}
static int mw3_codes_match(const rtk_t *rtk, int i, int j, int mode)
{
    int ncheck=(mode==3)?3:2,k;
    if (rtk->opt.nf<3||g_mw3.rtk!=rtk) return 1;
    if (g_mw3.code_ok[i]<ncheck||g_mw3.code_ok[j]<ncheck) return 1;
    for (k=0;k<ncheck;k++) {
        if (g_mw3.code_u[i][k]!=g_mw3.code_u[j][k]||
            g_mw3.code_r[i][k]!=g_mw3.code_r[j][k]) return 0;
    }
    return 1;
}
/* Geometry-free & ionosphere-free triple-frequency phase-closure coeffs (m/cyc):
 * gfif = IF(f1,f2) - IF(f1,f3) = a1*cp1 + a2*cp2 + a3*cp3. */
static int mw3_gfif_coeffs(double f1, double f2, double f3,
                           double *a1, double *a2, double *a3)
{
    double c_ns=CLIGHT*1E-9;
    double g1=f1*1E-9,g2=f2*1E-9,g3=f3*1E-9;
    double d12=g1*g1-g2*g2,d13=g1*g1-g3*g3;
    if (g1<=0.0||g2<=0.0||g3<=0.0||fabs(d12)<1E-6||fabs(d13)<1E-6||fabs(f2-f3)<1.0) return 0;
    *a1=c_ns*g1/d12-c_ns*g1/d13;
    *a2=-c_ns*g2/d12;
    *a3=c_ns*g3/d13;
    return isfinite(*a1)&&isfinite(*a2)&&isfinite(*a3);
}
/* Check triple-frequency carrier-phase closure (GFIF) to separate true cycle
 * slips (jumps >= ~3 cm on 1-cycle E1/L1/L2/L5 slip) from code multipath. */
static void detslp_gfif(rtk_t *rtk, const obsd_t *obs, const int *sat,
                        const int *iu, const int *ir, int ns, const nav_t *nav,
                        double tt, const double *el_base, unsigned char *gfif_clean)
{
    double thres=MAX(0.025,rtk->opt.thresslip*0.5);
    int i;
    for (i=0;i<ns;i++) {
        int s=sat[i]-1,sys=rtk->ssat[s].sys,f2,faux;
        double cp1,cp2,cp3,f1,fr2,fr3,f1b,f2b,f3b,a1,a2,a3,gfif,dgfif;
        double el_u,el_r;
        uint8_t cu[3],cr[3];
        int code_same=1,has_prev,slipped;
        gfif_clean[i]=0;
        if (sys==SYS_GLO) continue;
        f2=iflc_sat_f2(&rtk->opt,sat[i]);
        faux=iflc_sat_faux(&rtk->opt,sat[i]);
        if (faux<=0) continue;
        el_u=rtk->ssat[s].azel[1];
        el_r=(el_base&&el_base[s]>-PI)?el_base[s]:el_u;
        if (el_u<rtk->opt.elmin||el_r<rtk->opt.elmin) continue;
        cp1=sdobs(obs,iu[i],ir[i],0);
        cp2=sdobs(obs,iu[i],ir[i],f2);
        cp3=sdobs(obs,iu[i],ir[i],faux);
        if (cp1==0.0||cp2==0.0||cp3==0.0) continue;
        f1=sat2freq(sat[i],obs[iu[i]].code[0],nav);
        fr2=sat2freq(sat[i],obs[iu[i]].code[f2],nav);
        fr3=sat2freq(sat[i],obs[iu[i]].code[faux],nav);
        f1b=sat2freq(sat[i],obs[ir[i]].code[0],nav);
        f2b=sat2freq(sat[i],obs[ir[i]].code[f2],nav);
        f3b=sat2freq(sat[i],obs[ir[i]].code[faux],nav);
        if (f1<=0.0||fr2<=0.0||fr3<=0.0||fabs(f1-f1b)>=1.0||fabs(fr2-f2b)>=1.0||fabs(fr3-f3b)>=1.0) continue;
        if (!mw3_gfif_coeffs(f1,fr2,fr3,&a1,&a2,&a3)) continue;
        cu[0]=obs[iu[i]].code[0]; cu[1]=obs[iu[i]].code[f2]; cu[2]=obs[iu[i]].code[faux];
        cr[0]=obs[ir[i]].code[0]; cr[1]=obs[ir[i]].code[f2]; cr[2]=obs[ir[i]].code[faux];
        if (g_mw3.gfif_ok[s]) {
            for (int k=0;k<3;k++) {
                if (cu[k]!=g_mw3.gfif_code_u[s][k]||cr[k]!=g_mw3.gfif_code_r[s][k]) code_same=0;
            }
            if (fabs(timediff(obs[iu[i]].time,g_mw3.gfif_t[s]))<DTTOL) continue;
        }
        gfif=a1*cp1+a2*cp2+a3*cp3;
        if (!isfinite(gfif)) continue;
        has_prev=(g_mw3.gfif_ok[s]&&code_same&&
                  fabs(timediff(obs[iu[i]].time,g_mw3.gfif_t[s]))<=120.0&&
                  timediff(obs[iu[i]].time,g_mw3.gfif_t[s])*tt>=0.0);
        slipped=(rtk->ssat[s].slip[0]&LLI_SLIP)||
                (rtk->ssat[s].slip[f2]&LLI_SLIP)||
                (rtk->ssat[s].slip[faux]&LLI_SLIP);
        if (has_prev) {
            double se_u=MAX(0.15,sin(el_u)),se_r=MAX(0.15,sin(el_r));
            double thres_el=MIN(0.10,thres*sqrt(0.5+0.25/(se_u*se_u)+0.25/(se_r*se_r)));
            dgfif=gfif-g_mw3.gfif[s];
            if (fabs(dgfif)>thres_el) {
                /* If primary L1/L2 had no slip and jump matches integer f3 (L5/E5a)
                 * cycle slip, isolate it to faux instead of resetting L1/L2 IF bias. */
                if (!(rtk->ssat[s].slip[0]&LLI_SLIP)&&!(rtk->ssat[s].slip[f2]&LLI_SLIP)&&
                    fabs(dgfif-a3*ROUND(dgfif/a3))<0.015) {
                    rtk->ssat[s].slip[faux]|=LLI_SLIP;
                    errmsg(rtk,"slip detected GFIF L%d jump (sat=%2d dGFIF=%.3f)\n",
                           faux+1,sat[i],dgfif);
                }
                else {
                    rtk->ssat[s].slip[0]|=LLI_SLIP;
                    rtk->ssat[s].slip[f2]|=LLI_SLIP;
                    rtk->ssat[s].slip[faux]|=LLI_SLIP;
                    errmsg(rtk,"slip detected GFIF closure (sat=%2d dGFIF=%.3f)\n",
                           sat[i],dgfif);
                }
                slipped=1;
            }
            else if (!slipped) {
                /* All three carrier phases stayed closed: any large MW/EWL spike
                 * on this epoch is code multipath, not a phase cycle slip. */
                gfif_clean[i]=1;
            }
        }
        g_mw3.gfif[s]=gfif;
        g_mw3.gfif_t[s]=obs[iu[i]].time;
        g_mw3.gfif_ok[s]=1;
        memcpy(g_mw3.gfif_code_u[s],cu,3);
        memcpy(g_mw3.gfif_code_r[s],cr,3);
    }
}
static int mw_ewl_pair(const rtk_t *rtk, int i, int j)
{
    const ambc_t *a=rtk->ambc+i,*b=rtk->ambc+j;
    double va=mw_ewl_meanvar(a),vb=mw_ewl_meanvar(b),dd=a->LCv[2]-b->LCv[2],frac;
    if (va<0.0||vb<0.0||!isfinite(dd)||fabs(dd)>1E8||
        fabs(timediff(rtk->sol.time,a->epoch[3]))>120.0||
        fabs(timediff(rtk->sol.time,b->epoch[3]))>120.0) return 0;
    frac=fabs(dd-ROUND(dd));
    return frac<=0.25&&frac+3.0*sqrt(va+vb)<0.5;
}
static double mw_pair_margin(const rtk_t *rtk, int i, int j)
{
    const ambc_t *a=rtk->ambc+i,*b=rtk->ambc+j;
    double va=mw_meanvar(a),vb=mw_meanvar(b),dd=a->LC[0]-b->LC[0],frac,m;
    if (va<0.0||vb<0.0||!isfinite(dd)||fabs(dd)>1E8||
        a->n[2]!=b->n[2]||
        fabs(a->LC[1]-b->LC[1])>=1.0||fabs(a->LC[2]-b->LC[2])>=1.0) return -1.0;
    if (a->n[2]==3&&!mw_ewl_pair(rtk,i,j)) return -1.0;
    if (!mw3_codes_match(rtk,i,j,a->n[2])) return -1.0;
    frac=fabs(dd-ROUND(dd));
    if (frac>0.25) return -1.0;
    m=0.5-(frac+3.0*sqrt(va+vb));
    return m>0.0?m:-1.0;
}
static int mw_pair(const rtk_t *rtk, int i, int j)
{
    const ambc_t *a=rtk->ambc+i,*b=rtk->ambc+j;
    double va=mw_meanvar(a),vb=mw_meanvar(b),dd=a->LC[0]-b->LC[0],frac;
    if (va<0.0||vb<0.0||!isfinite(dd)||fabs(dd)>1E8||
        a->n[2]!=b->n[2]||
        fabs(a->LC[1]-b->LC[1])>=1.0||fabs(a->LC[2]-b->LC[2])>=1.0) return 0;
    if (a->n[2]==3&&!mw_ewl_pair(rtk,i,j)) return 0;
    if (!mw3_codes_match(rtk,i,j,a->n[2])) return 0;
    frac=fabs(dd-ROUND(dd));
    /* Three-sigma interval must lie inside one integer's rounding cell. */
    return frac<=0.25&&frac+3.0*sqrt(va+vb)<0.5;
}
/* temporal update of phase biases -------------------------------------------*/
static void udbias(rtk_t *rtk, double tt, const obsd_t *obs, const int *sat,
                   const int *iu, const int *ir, int ns, const nav_t *nav,
                   const double *el_base)
{
    double cp,pr,cp1,cp2,pr1,pr2,*bias,*mw_ep,*ewl_ep,*mw_vsc,*ewl_vsc,offset,freqi,freq1,freq2,C1,C2,d1,d2;
    int i,j,k,m,slip,rejc,reset,nf=NF(&rtk->opt),f2,n_mw;
    int *mw_ok,*mw_mode,*ewl_ok;
    unsigned char gfif_clean[MAXSAT]={0};

    trace(3,"udbias  : tt=%.3f ns=%d\n",tt,ns);
    if (rtk->opt.ionoopt==IONOOPT_IFLC&&rtk->opt.nf>=3) {
        mw3_sync_epoch(rtk,ns>0?obs[iu[0]].time:rtk->sol.time);
    }

    /* clear cycle slips */
    for (i=0;i<ns;i++) {
        for (k=0;k<rtk->opt.nf;k++) rtk->ssat[sat[i]-1].slip[k]&=0xFC;
    }

    /* detect cycle slip by doppler and phase difference */
    detslp_dop(rtk,obs,iu,ns,1,nav);  // rover
    if (rtk->opt.mode==PMODE_MOVEB)  // only check base if moving baseline
        detslp_dop(rtk,obs,ir,ns,2,nav);

    for (i=0;i<ns;i++) {
        // Detect cycle slip by code change.
        detslp_code(rtk, obs, iu[i], 1);
        detslp_code(rtk, obs, ir[i], 2);

        /* detect cycle slip by LLI */
        detslp_ll(rtk,obs,iu[i],1);
        detslp_ll(rtk,obs,ir[i],2);

        /* detect cycle slip by geometry-free phase jump */
        detslp_gf(rtk,obs,iu[i],ir[i],nav);

        /* update half-cycle valid flag */
        for (k=0;k<rtk->opt.nf&&k<NFREQ;k++) {
            rtk->ssat[sat[i]-1].half[k]=
                !((obs[iu[i]].LLI[k]&LLI_HALFC)||(obs[ir[i]].LLI[k]&LLI_HALFC));
        }
    }
    if (rtk->opt.ionoopt==IONOOPT_IFLC&&rtk->opt.nf>=3) {
        detslp_gfif(rtk,obs,sat,iu,ir,ns,nav,tt,el_base,gfif_clean);
    }
    for (k=0;k<nf;k++) {
        /* reset phase-bias if instantaneous AR or expire obs outage counter */
        for (i=1;i<=MAXSAT;i++) {

            reset=++rtk->ssat[i-1].outc[k]>(uint32_t)rtk->opt.maxout;
            if (reset&&rtk->opt.ionoopt==IONOOPT_IFLC) {
                reset_mw(rtk->ambc+i-1); mw3_reset_sat(i-1);
                g_mw3.if_mode[i-1]=0; g_mw3.if_f3[i-1]=0.0;
                g_mw3.if_f2[i-1]=0; g_mw3.if_faux[i-1]=0;
            }

            if (rtk->opt.modear==ARMODE_INST&&rtk->x[IB(i,k,&rtk->opt)]!=0.0) {
                initx(rtk,0.0,0.0,IB(i,k,&rtk->opt));
            }
            else if (reset&&rtk->x[IB(i,k,&rtk->opt)]!=0.0) {
                initx(rtk,0.0,0.0,IB(i,k,&rtk->opt));
                if (rtk->opt.ionoopt==IONOOPT_IFLC) {
                    reset_mw(rtk->ambc+i-1);
                    mw3_reset_sat(i-1);
                    g_mw3.if_mode[i-1]=0; g_mw3.if_f3[i-1]=0.0;
                    g_mw3.if_f2[i-1]=0; g_mw3.if_faux[i-1]=0;
                }
                trace(3,"udbias : obs outage counter overflow (sat=%3d L%d n=%d)\n",
                      i,k+1,rtk->ssat[i-1].outc[k]);
                rtk->ssat[i-1].outc[k]=0;
            }
            if (rtk->opt.modear!=ARMODE_INST&&reset) {
                rtk->ssat[i-1].lock[k]=-rtk->opt.minlock;
            }
        }
        /* update phase bias noise and check for cycle slips */
        for (i=0;i<ns;i++) {
            j=IB(sat[i],k,&rtk->opt);
            rtk->P[j+j*rtk->nx]+=rtk->opt.prn[0]*rtk->opt.prn[0]*fabs(tt);
            slip=rtk->ssat[sat[i]-1].slip[k];
            rejc=rtk->ssat[sat[i]-1].rejc[k];
            if (rtk->opt.ionoopt==IONOOPT_IFLC) {
                f2=iflc_sat_f2(&rtk->opt,sat[i]);
                slip|=rtk->ssat[sat[i]-1].slip[f2];
                if (rtk->opt.nf>=3&&g_mw3.if_mode[sat[i]-1]==3) {
                    int faux=iflc_sat_faux(&rtk->opt,sat[i]);
                    if (faux>0) slip|=rtk->ssat[sat[i]-1].slip[faux];
                }
            }
            if (!(slip&LLI_SLIP)&&rejc<2) continue;
            /* reset phase-bias state if detecting cycle slip or outlier */
            rtk->x[j]=0.0;
            rtk->ssat[sat[i]-1].rejc[k]=0;
            rtk->ssat[sat[i]-1].lock[k]=-rtk->opt.minlock;
            if (rtk->opt.ionoopt==IONOOPT_IFLC) {
                reset_mw_wl(rtk->ambc+sat[i]-1);
                mw3_reset_wl_codes(sat[i]-1);
                g_mw3.if_mode[sat[i]-1]=0;
                g_mw3.if_f3[sat[i]-1]=0.0;
                g_mw3.if_f2[sat[i]-1]=0;
                g_mw3.if_faux[sat[i]-1]=0;
                if (rtk->opt.nf>=3&&rtk->ssat[sat[i]-1].sys!=SYS_GLO) {
                    f2=iflc_sat_f2(&rtk->opt,sat[i]);
                    if (rtk->ssat[sat[i]-1].slip[f2]&LLI_SLIP) reset_mw_ewl(rtk->ambc+sat[i]-1);
                }
            }
            /* retain icbiases for GLONASS sats */
            if (rtk->ssat[sat[i]-1].sys!=SYS_GLO) rtk->ssat[sat[i]-1].icbias[k]=0;
        }
        if (rtk->opt.ionoopt==IONOOPT_IFLC&&rtk->opt.nf>=3) {
            for (i=0;i<ns;i++) {
                int sys=rtk->ssat[sat[i]-1].sys,faux;
                if (sys==SYS_GLO) continue;
                f2=iflc_sat_f2(&rtk->opt,sat[i]);
                faux=iflc_sat_faux(&rtk->opt,sat[i]);
                if ((faux>0&&(rtk->ssat[sat[i]-1].slip[faux]&LLI_SLIP))||
                    (rtk->ssat[sat[i]-1].slip[f2]&LLI_SLIP))
                    reset_mw_ewl(rtk->ambc+sat[i]-1);
            }
        }
        bias=zeros(ns,1);
        mw_ep=zeros(ns,1);
        ewl_ep=zeros(ns,1);
        mw_vsc=zeros(ns,1);
        ewl_vsc=zeros(ns,1);
        mw_ok=imat(ns,1);
        mw_mode=imat(ns,1);
        ewl_ok=imat(ns,1);
        for (i=0;i<ns;i++) { mw_ok[i]=0; mw_mode[i]=0; ewl_ok[i]=0; mw_vsc[i]=1.0; ewl_vsc[i]=0.0; }

        /* estimate approximate phase-bias by delta phase - delta code */
        double off_g[2][NFREQ]={{0}}; int cnt_g[2][NFREQ]={{0}};
        for (i=j=0,offset=0.0;i<ns;i++) {
            if (rtk->opt.ionoopt!=IONOOPT_IFLC) {
                /* phase diff between rover and base in cycles */
                cp=sdobs(obs,iu[i],ir[i],k); /* cycle */
                /* pseudorange diff between rover and base in meters */
                pr=sdobs(obs,iu[i],ir[i],k+NFREQ);
                freqi=sat2freq(sat[i],obs[iu[i]].code[k],nav);
                if (cp==0.0||pr==0.0||freqi==0.0) continue;
                /* estimate bias in cycles */
                bias[i]=cp-pr*freqi/CLIGHT;
            }
            else {  /* use ionosphere free calc with 2 freqs */
                f2=iflc_sat_f2(&rtk->opt,sat[i]);
                cp1=sdobs(obs,iu[i],ir[i],0);
                cp2=sdobs(obs,iu[i],ir[i],f2);
                pr1=sdobs(obs,iu[i],ir[i],NFREQ);
                pr2=sdobs(obs,iu[i],ir[i],NFREQ+f2);
                freq1=sat2freq(sat[i],obs[iu[i]].code[0],nav);
                freq2=sat2freq(sat[i],obs[iu[i]].code[f2],nav);
                if (cp1==0.0||cp2==0.0||pr1==0.0||pr2==0.0||freq1<=0.0||freq2<=0.0||fabs(freq1-freq2)<1.0) continue;

                C1= SQR(freq1)/(SQR(freq1)-SQR(freq2));
                C2=-SQR(freq2)/(SQR(freq1)-SQR(freq2));
                /* estimate bias in meters (IF_125 when triple-freq carrier is active) */
                bias[i]=(C1*cp1*CLIGHT/freq1+C2*cp2*CLIGHT/freq2)-(C1*pr1+C2*pr2);
                if (rtk->opt.nf>=3&&g_mw3.rtk==rtk&&g_mw3.if125_ep[sat[i]-1]) {
                    int faux=iflc_sat_faux(&rtk->opt,sat[i]);
                    double cp3b=faux>0?sdobs(obs,iu[i],ir[i],faux):0.0;
                    double pr3b=faux>0?sdobs(obs,iu[i],ir[i],NFREQ+faux):0.0;
                    double fr3b=faux>0?sat2freq(sat[i],obs[iu[i]].code[faux],nav):0.0;
                    double a125[3];
                    if (faux>0&&cp3b!=0.0&&pr3b!=0.0&&fr3b>0.0&&
                        mw3_if125_coeffs(freq1,freq2,fr3b,a125,NULL,NULL,NULL)) {
                        bias[i]=(a125[0]*cp1*CLIGHT/freq1+a125[1]*cp2*CLIGHT/freq2+
                                 a125[2]*cp3b*CLIGHT/fr3b)-
                                (a125[0]*pr1+a125[1]*pr2+a125[2]*pr3b);
                    }
                    else bias[i]=0.0;
                }

                /* single-differenced Melbourne-Wubbena bias in Wide-lane cycles */
                mw_ep[i]=(cp1-cp2)-((freq1-freq2)/CLIGHT)*((freq1*pr1+freq2*pr2)/(freq1+freq2));
                mw_vsc[i]=1.0;
                {
                    ambc_t *a=rtk->ambc+sat[i]-1;
                    double el_u=rtk->ssat[sat[i]-1].azel[1];
                    double el_r=(el_base&&el_base[sat[i]-1]>-PI)?el_base[sat[i]-1]:el_u;
                    double el_min_mw=MAX(rtk->opt.elmin,rtk->opt.elmaskar);
                    int good=isfinite(mw_ep[i])&&el_u>=el_min_mw&&el_r>=el_min_mw;
                    int sys=rtk->ssat[sat[i]-1].sys,mode=2;
                    int faux=iflc_sat_faux(&rtk->opt,sat[i]);
                    if (fabs(freq1-sat2freq(sat[i],obs[ir[i]].code[0],nav))>=1.0||
                        fabs(freq2-sat2freq(sat[i],obs[ir[i]].code[f2],nav))>=1.0) good=0;
                    for (int q=0;q<2;q++) for (int z=0;z<2;z++) {
                        int oi=q?ir[i]:iu[i],fi=z?f2:0;
                        double el_q=q?el_r:el_u;
                        if ((obs[oi].LLI[fi]&LLI_HALFC)||
                            (obs[oi].SNR[fi]>0.0&&obs[oi].SNR[fi]<30.0)||
                            testsnr(q,fi,el_q,obs[oi].SNR[fi],&rtk->opt.snrmask)) good=0;
                    }
                    if (a->n[0]>0&&(fabs(a->LC[1]-freq1)>=1.0||fabs(a->LC[2]-freq2)>=1.0)) {
                        reset_mw(a);
                        mw3_reset_sat(sat[i]-1);
                    }
                    if (rtk->opt.nf>=3&&sys!=SYS_GLO&&a->n[0]>0&&g_mw3.code_ok[sat[i]-1]>=2) {
                        int sidx=sat[i]-1;
                        if (obs[iu[i]].code[0]!=g_mw3.code_u[sidx][0]||
                            obs[ir[i]].code[0]!=g_mw3.code_r[sidx][0]||
                            obs[iu[i]].code[f2]!=g_mw3.code_u[sidx][1]||
                            obs[ir[i]].code[f2]!=g_mw3.code_r[sidx][1]||
                            (a->n[2]==3&&g_mw3.code_ok[sidx]>=3&&
                             (faux<=0||
                              obs[iu[i]].code[faux]!=g_mw3.code_u[sidx][2]||
                              obs[ir[i]].code[faux]!=g_mw3.code_r[sidx][2]))) {
                            reset_mw(a);
                            mw3_reset_sat(sidx);
                            gfif_clean[i]=0;
                        }
                    }
                    if (a->n[0]>0&&(fabs(timediff(obs[iu[i]].time,a->epoch[0]))>120.0||
                        timediff(obs[iu[i]].time,a->epoch[0])*tt<0.0)) {
                        reset_mw_wl(a);
                        mw3_reset_wl_codes(sat[i]-1);
                    }
                    if (a->n[1]>0&&(fabs(timediff(obs[iu[i]].time,a->epoch[3]))>120.0||
                        timediff(obs[iu[i]].time,a->epoch[3])*tt<0.0)) reset_mw_ewl(a);

                    /* Triple-frequency MW: optimal 3-freq code combination for WL + EWL(f2,faux) */
                    if (rtk->opt.nf>=3&&sys!=SYS_GLO&&faux>0) {
                        double pr3=sdobs(obs,iu[i],ir[i],NFREQ+faux);
                        double cp3=sdobs(obs,iu[i],ir[i],faux);
                        double freq3=sat2freq(sat[i],obs[iu[i]].code[faux],nav);
                        double freq3b=sat2freq(sat[i],obs[ir[i]].code[faux],nav);
                        double w3[3],vsc3=1.0;
                        int aux_pr_ok=(pr3!=0.0&&freq3>0.0&&fabs(freq3-freq3b)<1.0&&
                                       mw3_weights(freq1,freq2,freq3,w3,&vsc3));
                        if (aux_pr_ok) {
                            for (int q=0;q<2;q++) {
                                int oi=q?ir[i]:iu[i];
                                double el_q=q?el_r:el_u;
                                if ((obs[oi].SNR[faux]>0.0&&obs[oi].SNR[faux]<30.0)||
                                    testsnr(q,faux,el_q,obs[oi].SNR[faux],&rtk->opt.snrmask)) aux_pr_ok=0;
                            }
                        }
                        if (good&&aux_pr_ok) {
                            double mw3=(cp1-cp2)-((freq1-freq2)/CLIGHT)*(w3[0]*pr1+w3[1]*pr2+w3[2]*pr3);
                            if (isfinite(mw3)&&(a->n[0]==0||a->n[2]==3)) {
                                mw_ep[i]=mw3;
                                mw_vsc[i]=vsc3;
                                mode=3;
                            }
                            else if (a->n[0]>0&&a->n[2]==2) {
                                /* Keep existing 2-freq WL arc consistent without mixing modes. */
                                mode=2;
                            }
                        }
                        else if (good&&a->n[0]>0&&a->n[2]==3) {
                            /* Never mix 2-freq sample into a 3-freq DCB-locked arc. */
                            good=0;
                        }
                        if (aux_pr_ok&&cp2!=0.0&&cp3!=0.0&&el_u>=el_min_mw&&el_r>=el_min_mw) {
                            int eok=1;
                            double fa=freq3,fb=freq2,cpa=cp3,cpb=cp2,pra=pr3,prb=pr2;
                            double ewl,sc;
                            if (fa<fb) {
                                double tmp;
                                tmp=fa; fa=fb; fb=tmp;
                                tmp=cpa; cpa=cpb; cpb=tmp;
                                tmp=pra; pra=prb; prb=tmp;
                            }
                            for (int q=0;q<2;q++) {
                                int oi=q?ir[i]:iu[i];
                                double el_q=q?el_r:el_u;
                                if ((obs[oi].LLI[faux]&LLI_HALFC)||(obs[oi].LLI[f2]&LLI_HALFC)||
                                    (obs[oi].SNR[f2]>0.0&&obs[oi].SNR[f2]<30.0)||
                                    testsnr(q,f2,el_q,obs[oi].SNR[f2],&rtk->opt.snrmask)) eok=0;
                            }
                            ewl=(cpa-cpb)-((fa-fb)/CLIGHT)*((fa*pra+fb*prb)/(fa+fb));
                            sc=(fa-fb)/(freq1-freq2);
                            if (eok&&isfinite(ewl)&&isfinite(sc)&&sc>0.0) {
                                ewl_ep[i]=ewl;
                                ewl_vsc[i]=sc*sc;
                                ewl_ok[i]=1;
                            }
                        }
                    }
                    mw_ok[i]=good;
                    mw_mode[i]=mode;
                    a->LC[1]=freq1; a->LC[2]=freq2;
                }
            }
            if (bias[i]!=0.0&&rtk->x[IB(sat[i],k,&rtk->opt)]!=0.0) {
                if (rtk->opt.ionoopt==IONOOPT_IFLC&&rtk->opt.nf>=3) {
                    int m3=(g_mw3.if_mode[sat[i]-1]==3)?1:0;
                    int f2o=iflc_sat_f2(&rtk->opt,sat[i]);
                    if (f2o>=0&&f2o<NFREQ) {
                        off_g[m3][f2o]+=bias[i]-rtk->x[IB(sat[i],k,&rtk->opt)];
                        cnt_g[m3][f2o]++;
                    }
                }
                else {
                    offset+=bias[i]-rtk->x[IB(sat[i],k,&rtk->opt)];
                    j++;
                }
            }
        }
        /* A common phase/code jump invalidates the old arc. Never shift an
         * old, arbitrarily precise mean on the strength of one satellite. */
        if (rtk->opt.ionoopt==IONOOPT_IFLC) {
            static const int syss[6]={SYS_GPS,SYS_GLO,SYS_GAL,SYS_CMP,SYS_QZS,SYS_IRN};
            for (m=0;m<6;m++) {
                double jumps[MAXSAT],med;
                int nj=0,nagree=0;
                for (i=0;i<ns;i++) {
                    if (mw_ok[i]&&rtk->ssat[sat[i]-1].sys==syss[m]&&rtk->ambc[sat[i]-1].n[0]>0&&rtk->ambc[sat[i]-1].n[2]==mw_mode[i])
                        jumps[nj++]=mw_ep[i]-rtk->ambc[sat[i]-1].LC[0];
                }
                if (nj<3) continue;
                qsort(jumps,nj,sizeof(double),cmpdop); med=jumps[nj/2];
                for (i=0;i<nj;i++) if (fabs(jumps[i]-med)<1.0) nagree++;
                if (fabs(med)<=2.0||nagree*3<nj*2) continue;
                for (i=0;i<MAXSAT;i++) if (rtk->ssat[i].sys==syss[m]) { reset_mw(rtk->ambc+i); mw3_reset_wl_codes(i); }
            }
            if (rtk->opt.nf>=3) {
                for (m=0;m<6;m++) {
                    double jumps[MAXSAT],med;
                    int nj=0,nagree=0;
                    if (syss[m]==SYS_GLO) continue;
                    for (i=0;i<ns;i++) {
                        if (ewl_ok[i]&&rtk->ssat[sat[i]-1].sys==syss[m]&&rtk->ambc[sat[i]-1].n[1]>0)
                            jumps[nj++]=ewl_ep[i]-rtk->ambc[sat[i]-1].LCv[2];
                    }
                    if (nj<3) continue;
                    qsort(jumps,nj,sizeof(double),cmpdop); med=jumps[nj/2];
                    for (i=0;i<nj;i++) if (fabs(jumps[i]-med)<0.5) nagree++;
                    if (fabs(med)<=1.0||nagree*3<nj*2) continue;
                    for (i=0;i<MAXSAT;i++) if (rtk->ssat[i].sys==syss[m]) reset_mw_ewl(rtk->ambc+i);
                }
            }
            for (i=0;i<ns;i++) {
                ambc_t *a=rtk->ambc+sat[i]-1;
                double el_u=rtk->ssat[sat[i]-1].azel[1];
                double el_r=(el_base&&el_base[sat[i]-1]>-PI)?el_base[sat[i]-1]:el_u;
                double se_u=MAX(0.1,sin(el_u)),se_r=MAX(0.1,sin(el_r));
                double codevar_base=SQR(0.25)*(0.5+0.25/SQR(se_u)+0.25/SQR(se_r));
                int dup=(a->n[0]>0&&(fabs(timediff(obs[iu[i]].time,a->epoch[0]))<DTTOL||
                                     fabs(timediff(obs[ir[i]].time,a->epoch[2]))<DTTOL));
                if (mw_ok[i]&&!dup) {
                    int sidx=sat[i]-1,skip_wl=0;
                    if (a->n[0]>0&&fabs(mw_ep[i]-a->LC[0])>4.0) {
                        if (rtk->opt.nf>=3&&gfif_clean[i]) {
                            /* Pure code multipath spike: keep converged MW arc intact. */
                            errmsg(rtk,"MW code multipath skipped via GFIF (sat=%2d dMW=%.2f)\n",
                                   sat[i],mw_ep[i]-a->LC[0]);
                            skip_wl=1;
                        }
                        else {
                            reset_mw_wl(a);
                            mw3_reset_wl_codes(sidx);
                        }
                    }
                    if (!skip_wl) {
                        f2=iflc_sat_f2(&rtk->opt,sat[i]);
                        freq1=sat2freq(sat[i],obs[iu[i]].code[0],nav);
                        freq2=sat2freq(sat[i],obs[iu[i]].code[f2],nav);
                        a->LC[1]=freq1; a->LC[2]=freq2;
                        if (a->n[0]==0) {
                            a->epoch[1]=obs[iu[i]].time;
                            a->n[2]=mw_mode[i];
                            if (rtk->opt.nf>=3&&rtk->ssat[sidx].sys!=SYS_GLO) {
                                int faux=iflc_sat_faux(&rtk->opt,sat[i]);
                                g_mw3.code_u[sidx][0]=obs[iu[i]].code[0];
                                g_mw3.code_r[sidx][0]=obs[ir[i]].code[0];
                                g_mw3.code_u[sidx][1]=obs[iu[i]].code[f2];
                                g_mw3.code_r[sidx][1]=obs[ir[i]].code[f2];
                                g_mw3.code_u[sidx][2]=(mw_mode[i]==3&&faux>0)?obs[iu[i]].code[faux]:0;
                                g_mw3.code_r[sidx][2]=(mw_mode[i]==3&&faux>0)?obs[ir[i]].code[faux]:0;
                                g_mw3.code_ok[sidx]=(uint8_t)mw_mode[i];
                            }
                        }
                        a->epoch[0]=obs[iu[i]].time; a->epoch[2]=obs[ir[i]].time;
                        n_mw=++a->n[0];
                        d1=mw_ep[i]-a->LC[0]; a->LC[0]+=d1/n_mw;
                        d2=mw_ep[i]-a->LC[0]; a->LCv[0]+=d1*d2;
                        a->LC[3]+=(codevar_base*mw_vsc[i]-a->LC[3])/n_mw;
                    }
                }
                if (ewl_ok[i]&&(a->n[1]==0||fabs(timediff(obs[iu[i]].time,a->epoch[3]))>=DTTOL)) {
                    int skip_ewl=0;
                    if (a->n[1]>0&&fabs(ewl_ep[i]-a->LCv[2])>2.0) {
                        if (rtk->opt.nf>=3&&gfif_clean[i]) {
                            errmsg(rtk,"EWL code multipath skipped via GFIF (sat=%2d dEWL=%.2f)\n",
                                   sat[i],ewl_ep[i]-a->LCv[2]);
                            skip_ewl=1;
                        }
                        else {
                            reset_mw_ewl(a);
                        }
                    }
                    if (!skip_ewl) {
                        a->epoch[3]=obs[iu[i]].time;
                        n_mw=++a->n[1];
                        d1=ewl_ep[i]-a->LCv[2]; a->LCv[2]+=d1/n_mw;
                        d2=ewl_ep[i]-a->LCv[2]; a->LCv[1]+=d1*d2;
                        a->LCv[3]+=(codevar_base*ewl_vsc[i]-a->LCv[3])/n_mw;
                    }
                }
            }
        }
        /* correct phase-bias offset to ensure phase-code coherency (keep IF_12/IF_125 and f2 disjoint) */
        if (rtk->opt.ionoopt==IONOOPT_IFLC&&rtk->opt.nf>=3) {
            for (i=1;i<=MAXSAT;i++) {
                int m3=(g_mw3.if_mode[i-1]==3)?1:0;
                int f2o=iflc_sat_f2(&rtk->opt,i);
                if (rtk->x[IB(i,k,&rtk->opt)]==0.0) continue;
                if (f2o>=0&&f2o<NFREQ&&cnt_g[m3][f2o]>0)
                    rtk->x[IB(i,k,&rtk->opt)]+=off_g[m3][f2o]/cnt_g[m3][f2o];
            }
        }
        else if (j>0) {
            for (i=1;i<=MAXSAT;i++) {
                if (rtk->x[IB(i,k,&rtk->opt)]!=0.0)
                    rtk->x[IB(i,k,&rtk->opt)]+=offset/j;
            }
        }
        /* set initial states of phase-bias */
        for (i=0;i<ns;i++) {
            if (bias[i]==0.0||rtk->x[IB(sat[i],k,&rtk->opt)]!=0.0) continue;
            initx(rtk,bias[i],SQR(rtk->opt.std[0]),IB(sat[i],k,&rtk->opt));
            if (rtk->opt.ionoopt==IONOOPT_IFLC&&rtk->opt.nf>=3&&g_mw3.rtk==rtk) {
                int f2i=iflc_sat_f2(&rtk->opt,sat[i]);
                int fauxi=iflc_sat_faux(&rtk->opt,sat[i]);
                g_mw3.if_f2[sat[i]-1]=(uint8_t)f2i;
                g_mw3.if_faux[sat[i]-1]=(uint8_t)fauxi;
                if (g_mw3.if125_ep[sat[i]-1]&&fauxi>0) {
                    g_mw3.if_mode[sat[i]-1]=3;
                    g_mw3.if_f3[sat[i]-1]=sat2freq(sat[i],obs[iu[i]].code[fauxi],nav);
                    trace(3,"     sat=%3d: IF_125 active (f2=%d faux=%d f3=%.0f Hz)\n",sat[i],f2i,fauxi,g_mw3.if_f3[sat[i]-1]);
                }
                else {
                    g_mw3.if_mode[sat[i]-1]=2;
                    g_mw3.if_f3[sat[i]-1]=0.0;
                    if (rtk->ssat[sat[i]-1].sys==SYS_CMP)
                        trace(3,"     sat=%3d: BDS IF pair f2=%d faux=%d\n",sat[i],f2i,fauxi);
                }
            }
            trace(3,"     sat=%3d, F=%d: init phase=%.3f\n",sat[i],k+1,bias[i]);
            if (rtk->opt.modear!=ARMODE_INST) {
                rtk->ssat[sat[i]-1].lock[k]=-rtk->opt.minlock;
            }
        }
        free(bias);
        free(mw_ep);
        free(ewl_ep);
        free(mw_vsc);
        free(ewl_vsc);
        free(mw_ok);
        free(mw_mode);
        free(ewl_ok);
    }
}
/* Temporal update of states --------------------------------------------------*/
static void udstate(rtk_t *rtk, const obsd_t *obs, const int *sat,
                    const int *iu, const int *ir, int ns, const nav_t *nav,
                    const double *el_base)
{
    trace(3,"udstate : ns=%d\n",ns);
    
    double tt=rtk->tt;

    /* Temporal update of position/velocity/acceleration */
    udpos(rtk,tt);

    /* Temporal update of ionospheric parameters */
    if (rtk->opt.ionoopt==IONOOPT_EST || rtk->opt.tropopt>=TROPOPT_EST) {
        double dr[3], bl=baseline(rtk->x,rtk->rb,dr);
        if (rtk->opt.ionoopt==IONOOPT_EST) {
            udion(rtk,tt,bl,sat,ns,el_base);
        }
        /* Temporal update of tropospheric parameters */
        if (rtk->opt.tropopt>=TROPOPT_EST) {
            udtrop(rtk,tt,bl);
        }
    }
    /* Temporal update of receiver h/w bias */
    if (rtk->opt.glomodear==GLO_ARMODE_AUTOCAL&&(rtk->opt.navsys&SYS_GLO)) {
        udrcvbias(rtk,tt);
    }
    /* Temporal update of phase-bias */
    if (rtk->opt.mode>PMODE_DGPS) {
        udbias(rtk,tt,obs,sat,iu,ir,ns,nav,el_base);
    }
}
/* UD (undifferenced) phase/code residual for satellite ----------------------*/
static void zdres_sat(int base, double r, const obsd_t *obs, const nav_t *nav,
                      const double *azel, const double *dant,
                      const prcopt_t *opt, double *y, double *freq)
{
    double freq1,freq2,C1,C2,dant_if;
    int i,nf=NF(opt),f2;

    if (opt->ionoopt==IONOOPT_IFLC) { /* iono-free linear combination */
        freq1=sat2freq(obs->sat,obs->code[0],nav);
        f2=iflc_sat_f2(opt,obs->sat);
        freq2=sat2freq(obs->sat,obs->code[f2],nav);

        if (freq1==0.0||freq2==0.0) return;

        if (testsnr(base,0,azel[1],obs->SNR[0],&opt->snrmask)||
            testsnr(base,f2,azel[1],obs->SNR[f2],&opt->snrmask)) return;

        if (opt->nf>=3&&obs->sat>=1&&obs->sat<=MAXSAT&&g_mw3.if125_ep[obs->sat-1]) {
            int faux=iflc_sat_faux(opt,obs->sat);
            double freq3=faux>0?sat2freq(obs->sat,obs->code[faux],nav):0.0;
            double a125[3];
            if (faux<=0||freq3<=0.0||testsnr(base,faux,azel[1],obs->SNR[faux],&opt->snrmask)||
                !mw3_if125_coeffs(freq1,freq2,freq3,a125,NULL,NULL,NULL)) return;
            dant_if=a125[0]*dant[0]+a125[1]*dant[f2]+a125[2]*dant[faux];
            if (obs->L[0]!=0.0&&obs->L[f2]!=0.0&&obs->L[faux]!=0.0) {
                y[0]=a125[0]*obs->L[0]*CLIGHT/freq1+a125[1]*obs->L[f2]*CLIGHT/freq2+
                     a125[2]*obs->L[faux]*CLIGHT/freq3-r-dant_if;
            }
            if (obs->P[0]!=0.0&&obs->P[f2]!=0.0&&obs->P[faux]!=0.0) {
                y[nf]=a125[0]*obs->P[0]+a125[1]*obs->P[f2]+a125[2]*obs->P[faux]-r-dant_if;
            }
            freq[0]=1.0;
            return;
        }

        C1= SQR(freq1)/(SQR(freq1)-SQR(freq2));
        C2=-SQR(freq2)/(SQR(freq1)-SQR(freq2));
        dant_if=C1*dant[0]+C2*dant[f2];

        if (obs->L[0]!=0.0&&obs->L[f2]!=0.0) {
            y[0]=C1*obs->L[0]*CLIGHT/freq1+C2*obs->L[f2]*CLIGHT/freq2-r-dant_if;
        }
        if (obs->P[0]!=0.0&&obs->P[f2]!=0.0) {
            y[nf]=C1*obs->P[0]+C2*obs->P[f2]-r-dant_if;
        }
        freq[0]=1.0;
    }
    else {
        for (i=0;i<nf;i++) {
            if ((freq[i]=sat2freq(obs->sat,obs->code[i],nav))==0.0) continue;

            /* check SNR mask */
            if (testsnr(base,i,azel[1],obs->SNR[i],&opt->snrmask)) {
                continue;
            }
            /* residuals = observable - estimated range */
            if (obs->L[i]!=0.0) y[i   ]=obs->L[i]*CLIGHT/freq[i]-r-dant[i];
            if (obs->P[i]!=0.0) y[i+nf]=obs->P[i]               -r-dant[i];
            trace(4,"zdres_sat: %d: L=%.6f P=%.6f r=%.6f f=%.0f\n",obs->sat,obs->L[i],
                obs->P[i],r,freq[i]);
        }
    }
}
/* undifferenced phase/code residuals ----------------------------------------
    calculate zero diff residuals [observed pseudorange - range]
        output is in y[0:nu-1], only shared input with base is nav
 args:  I   base:  1=base,0=rover
        I   obs  = sat observations
        I   n    = # of sats
        I   rs [(0:2)+i*6]= sat position {x,y,z} (m)
        I   dts[(0:1)+i*2]= sat clock {bias,drift} (s|s/s)
        I   var  = variance of ephemeris
        I   svh  = sat health flags
        I   nav  = sat nav data
        I   rr   = rcvr pos (x,y,z)
        I   opt  = options
        O   y[(0:1)+i*2] = zero diff residuals {phase,code} (m)
        O   e    = line of sight unit vectors to sats
        O   azel = [az, el] to sats                                           */
/* evaluate VMF3/V3GR tropospheric delay, mapping functions, and gradients -----*/
static int vmf_eval(const prcopt_t *opt, int sta, gtime_t time,
                    const double *pos, const double *azel,
                    double *zhd_o, double *zwd_o, double *mfh_o,
                    double *mfw_o, double *grad_o)
{
    const double ep2000[6]={2000,1,1,12,0,0};
    double mjd,bc[4],bh,bw,ch,cw;
    double sine,beta,gamma,topcon,mfh,mfw,ht_corr_coef,ht_corr;
    double zhd,zwd,ah,aw,gnh,geh,gnw,gew,el,az,se,te,mgh,mgw;
    int n,i,i0,i1;

    if (!opt||(sta!=0&&sta!=1)||opt->nvmf[sta]<2||!opt->vmf[sta]) return 0;
    n=opt->nvmf[sta];
    mjd=51544.5+timediff(gpst2utc(time),epoch2time(ep2000))/86400.0;

    if (!isfinite(mjd)||mjd<opt->vmf[sta][0].mjd-1E-9||mjd>opt->vmf[sta][n-1].mjd+1E-9) return 0;
    if (mjd<=opt->vmf[sta][0].mjd) {
        i0=i1=0;
    }
    else if (mjd>=opt->vmf[sta][n-1].mjd) {
        i0=i1=n-1;
    }
    else {
        i0=0; i1=n-1;
        for (i=0;i<n-1;i++) {
            if (mjd>=opt->vmf[sta][i].mjd&&mjd<=opt->vmf[sta][i+1].mjd) {
                i0=i; i1=i+1; break;
            }
        }
    }
    if (i0!=i1&&(opt->vmf[sta][i1].mjd-opt->vmf[sta][i0].mjd<=0.0||
        opt->vmf[sta][i1].mjd-opt->vmf[sta][i0].mjd>0.250001)) return 0;
    if (i0==i1) {
        zhd=opt->vmf[sta][i0].zhd; zwd=opt->vmf[sta][i0].zwd;
        ah =opt->vmf[sta][i0].ah;  aw =opt->vmf[sta][i0].aw;
        gnh=opt->vmf[sta][i0].gnh; geh=opt->vmf[sta][i0].geh;
        gnw=opt->vmf[sta][i0].gnw; gew=opt->vmf[sta][i0].gew;
    }
    else {
        double w=(mjd-opt->vmf[sta][i0].mjd)/(opt->vmf[sta][i1].mjd-opt->vmf[sta][i0].mjd);
        zhd=(1.0-w)*opt->vmf[sta][i0].zhd+w*opt->vmf[sta][i1].zhd;
        zwd=(1.0-w)*opt->vmf[sta][i0].zwd+w*opt->vmf[sta][i1].zwd;
        ah =(1.0-w)*opt->vmf[sta][i0].ah +w*opt->vmf[sta][i1].ah;
        aw =(1.0-w)*opt->vmf[sta][i0].aw +w*opt->vmf[sta][i1].aw;
        gnh=(1.0-w)*opt->vmf[sta][i0].gnh+w*opt->vmf[sta][i1].gnh;
        geh=(1.0-w)*opt->vmf[sta][i0].geh+w*opt->vmf[sta][i1].geh;
        gnw=(1.0-w)*opt->vmf[sta][i0].gnw+w*opt->vmf[sta][i1].gnw;
        gew=(1.0-w)*opt->vmf[sta][i0].gew+w*opt->vmf[sta][i1].gew;
    }

    az=azel[0]; el=azel[1];
    sine=sin(el>0.01?el:0.01);
    if (!isfinite(zhd)||!isfinite(zwd)||!isfinite(ah)||!isfinite(aw)||
        !isfinite(gnh)||!isfinite(geh)||!isfinite(gnw)||!isfinite(gew)||
        zhd<=0.0||zhd>5.0||zwd<0.0||zwd>2.0||ah<=0.0||ah>=0.01||aw<=0.0||aw>=0.01||
        !isfinite(pos[0])||!isfinite(pos[1])||!isfinite(pos[2])||
        !isfinite(az)||!isfinite(el)||el<=0.0||el>PI/2.0+1E-9) return 0;
    vmf3_bc(pos[0],pos[1],time2doy(gpst2utc(time)),bc);
    bh=bc[0];bw=bc[1];ch=bc[2];cw=bc[3];
    beta=bh/(sine+ch);
    gamma=ah/(sine+beta);
    topcon=1.0+ah/(1.0+bh/(1.0+ch));
    mfh=topcon/(sine+gamma);

    ht_corr_coef=1.0/sine-(1.0+2.53e-5/(1.0+5.49e-3/(1.0+1.14e-3)))/
                          (sine+2.53e-5/(sine+5.49e-3/(sine+1.14e-3)));
    ht_corr=ht_corr_coef*(pos[2]/1000.0);
    mfh+=ht_corr;

    beta=bw/(sine+cw);
    gamma=aw/(sine+beta);
    topcon=1.0+aw/(1.0+bw/(1.0+cw));
    mfw=topcon/(sine+gamma);

    *zhd_o=zhd; *zwd_o=zwd; *mfh_o=mfh; *mfw_o=mfw;
    if (el>0.01) {
        se=sin(el); te=tan(el);
        mgh=1.0/(se*te+0.0031);
        mgw=1.0/(se*te+0.0007);
        *grad_o=(mgh*(gnh*cos(az)+geh*sin(az))+mgw*(gnw*cos(az)+gew*sin(az)))*1e-3;
    }
    else {
        *grad_o=0.0;
    }
    return 1;
}
/* zero-differenced phase/code residuals -------------------------------------*/
static int zdres(int base, const obsd_t *obs, int n, const double *rs,
                 const double *dts, const double *var, const int *svh,
                 const nav_t *nav, const double *rr, const prcopt_t *opt,
                 double *y, double *e, double *azel, double *freq)
{
    double r,rr_[3],pos[3],dant[NFREQ]={0},disp[3];
    double mapfh,zhd,zazel[]={0.0,90.0*D2R};
    int i,nf=NF(opt);

    trace(3,"zdres   : n=%d rr=%.2f %.2f %.2f\n",n,rr[0], rr[1], rr[2]);

    /* init residuals to zero */
    for (i=0;i<n*nf*2;i++) y[i]=0.0;

    if (norm(rr, 3) <= RE_WGS84/2) return 0; /* No receiver position */

    /* rr_ = local copy of rcvr pos */
    for (i=0;i<3;i++) rr_[i]=rr[i];

    /* adjust rcvr pos for earth tide correction */
    if (opt->tidecorr) {
        tidedisp(gpst2utc(obs[0].time),rr_,opt->tidecorr,&nav->erp,
                 opt->odisp[base],disp);
        for (i=0;i<3;i++) rr_[i]+=disp[i];
    }
    /* translate rcvr pos from ecef to geodetic */
    ecef2pos(rr_,pos);

    /* loop through satellites */
    for (i=0;i<n;i++) {
        /* compute geometric-range and azimuth/elevation angle */
        if ((r=geodist(rs+i*6,rr_,e+i*3))<=0.0) continue;
        if (satazel(pos,e+i*3,azel+i*2)<opt->elmin) continue;

        /* excluded satellite? */
        if (satexclude(obs[i].sat,var[i],svh[i],opt)) continue;

        /* adjust range for satellite clock-bias */
        r+=-CLIGHT*dts[i*2];

        /* adjust range for troposphere delay model */
        {
            double vzhd,vzwd,vmfh,vmfw,vgrad;
            if (vmf_eval(opt,base,obs[0].time,pos,azel+i*2,&vzhd,&vzwd,&vmfh,&vmfw,&vgrad)) {
                zhd=vzhd; mapfh=vmfh;
                if (opt->tropopt>=TROPOPT_EST) {
                    r+=vmfh*vzhd+vgrad;
                }
                else {
                    r+=vmfh*vzhd+vmfw*vzwd+vgrad;
                }
            }
            else {
                if (opt->nvmf[base]>0) {
                    trace(2,"VMF table unavailable/invalid at observation epoch\n");
                    return 0; /* an explicitly supplied table must not silently fall back */
                }
                zhd=tropmodel(obs[0].time,pos,zazel,0.0);
                mapfh=tropmapf(obs[i].time,pos,azel+i*2,NULL);
                r+=mapfh*zhd;
            }
        }

        /* calc receiver antenna phase center correction */
        antmodel_sys(opt->pcvr+base,opt->antdel[base],azel+i*2,opt->posopt[1],
                     satsys(obs[i].sat,NULL),dant);

        /* calc undifferenced phase/code residual for satellite */
        trace(4,"sat=%d r=%.6f c*dts=%.6f zhd=%.6f map=%.6f\n",obs[i].sat,r,CLIGHT*dts[i*2],zhd,mapfh);
        zdres_sat(base,r,obs+i,nav,azel+i*2,dant,opt,y+i*nf*2,freq+i*nf);
    }
    trace(4,"rr_=%.3f %.3f %.3f\n",rr_[0],rr_[1],rr_[2]);
    trace(4,"pos=%.9f %.9f %.3f\n",pos[0]*R2D,pos[1]*R2D,pos[2]);
    for (i=0;i<n;i++) {
        if ((obs[i].L[0]==0&&obs[i].L[1]==0&&obs[i].L[2]==0)||base==0) continue;
        trace(3,"sat=%2d rs=%13.3f %13.3f %13.3f dts=%13.10f az=%6.1f el=%5.1f\n",
              obs[i].sat,rs[i*6],rs[1+i*6],rs[2+i*6],dts[i*2],azel[i*2]*R2D,
              azel[1+i*2]*R2D);
    }
    trace(3,"y=\n"); tracemat(3,y,nf*2,n,13,3);

    return 1;
}
/* test valid observation data -----------------------------------------------*/
static int validobs(int i, int j, int f, int nf, double *y)
{
    /* check for valid residuals */
    return y[f+i*nf*2]!=0.0&&y[f+j*nf*2]!=0.0;
}
/* double-differenced measurement error covariance ---------------------------
*
*   nb[n]:  # of sat pairs in group
*   n:      # of groups (2 for each system, phase and code)
*   Ri[nv]: variances of first sats in double diff pairs
*   Rj[nv]: variances of 2nd sats in double diff pairs
*   nv:     total # of sat pairs
*   R[nv][nv]:  double diff measurement err covariance matrix       */
static void ddcov(const int *nb, int n, const double *Ri, const double *Rj,
                  int nv, double *R)
{
    int i,j,k=0,b;

    trace(4,"ddcov   : n=%d\n",n);

    for (i=0;i<nv*nv;i++) R[i]=0.0;
    for (b=0;b<n;k+=nb[b++]) {  /* loop through each system */

        for (i=0;i<nb[b];i++) for (j=0;j<nb[b];j++) {
            R[k+i+(k+j)*nv]=Ri[k+i]+(i==j?Rj[k+i]:0.0);
        }
    }
    trace(5,"R=\n"); tracemat(5,R,nv,nv,8,6);
}
/* baseline length constraint ------------------------------------------------*/
static int constbl(rtk_t *rtk, const double *x, const double *P, double *v,
                   double *H, double *Ri, double *Rj, int index)
{
    const double thres=0.1; /* threshold for nonlinearity (v.2.3.0) */
    double xb[3],b[3],bb,var=0.0;
    int i;

    trace(4,"constbl : \n");

    /* time-adjusted baseline vector and length */
    for (i=0;i<3;i++) {
        xb[i]=rtk->rb[i];
        b[i]=x[i]-xb[i];
    }
    bb=norm(b,3);

    /* approximate variance of solution */
    if (P) {
        for (i=0;i<3;i++) var+=P[i+i*rtk->nx];
        var/=3.0;
    }
    /* check nonlinearity */
    if (var>SQR(thres*bb)) {
        trace(3,"constbl : pos variance large (bb=%.3f var=%.3f)\n",bb,var);
        /* return 0; */ /* threshold too strict for all use cases, report error but continue on */

    }
    /* constraint to baseline length */
    v[index]=rtk->opt.baseline[0]-bb;
    if (H) {
        for (i=0;i<3;i++) H[i+index*rtk->nx]=b[i]/bb;
    }
    Ri[index]=0.0;
    Rj[index]=SQR(rtk->opt.baseline[1]);

    trace(3,"constbl : baseline len   v=%13.3f R=%8.6f\n",v[index],Rj[index]);

    return 1;
}
/* precise tropospheric model -------------------------------------------------*/
static double prectrop(gtime_t time, const double *pos, int r,
                       const double *azel, const prcopt_t *opt, const double *x,
                       double *dtdx)
{
    double m_w=0.0,cotz,grad_n,grad_e;
    int i=IT(r,opt);

    /* wet mapping function */
    {
        double vzhd,vzwd,vmfh,vmfw,vgrad;
        if (vmf_eval(opt,r,time,pos,azel,&vzhd,&vzwd,&vmfh,&vmfw,&vgrad)) {
            m_w=vmfw;
        }
        else {
            tropmapf(time,pos,azel,&m_w);
        }
    }

    if (opt->tropopt>=TROPOPT_ESTG&&azel[1]>0.0) {

        /* m_w=m_0+m_0*cot(el)*(Gn*cos(az)+Ge*sin(az)): ref [6] */
        cotz=1.0/tan(azel[1]);
        grad_n=m_w*cotz*cos(azel[0]);
        grad_e=m_w*cotz*sin(azel[0]);
        m_w+=grad_n*x[i+1]+grad_e*x[i+2];
        dtdx[1]=grad_n*x[i];
        dtdx[2]=grad_e*x[i];
    }
    else dtdx[1]=dtdx[2]=0.0;
    dtdx[0]=m_w;
    return m_w*x[i];
}
/* test satellite system (m=0:GPS/SBS,1:GLO,2:GAL,3:BDS,4:QZS,5:IRN) ---------*/
static int test_sys(int sys, int m)
{
    switch (sys) {
        case SYS_GPS: return m==0;
        case SYS_SBS: return m==0;
        case SYS_GLO: return m==1;
        case SYS_GAL: return m==2;
        case SYS_CMP: return m==3;
        case SYS_QZS: return m==4;
        case SYS_IRN: return m==5;
    }
    return 0;
}
/* double-differenced residuals and partial derivatives  -----------------------------------
        O rtk->ssat[i].resp[j] = residual pseudorange error
        O rtk->ssat[i].resc[j] = residual carrier phase error
        I rtk->rb= base location
        I dt = time diff between base and rover observations
        I x = rover pos & vel and sat phase biases (float solution)
        I P = error covariance matrix of float states
        I sat = list of common sats
        I y = zero diff residuals (code and phase, base and rover)
        I e = line of sight unit vectors to sats
        I azel = [az, el] to sats
        I iu,ir = user and ref indices to sats
        I ns = # of sats
        O v = double diff innovations (measurement-model) (phase and code)
        O H = linearized translation from innovations to states (az/el to sats)
        O R = measurement error covariances
        O vflg = bit encoded list of sats used for each double diff  */
static int ddres(rtk_t *rtk, const nav_t *nav, const obsd_t *obs, double dt, const double *x,
                 const double *P, const int *sat, double *y, double *e,
                 double *azel, double *freq, const int *iu, const int *ir,
                 int ns, double *v, double *H, double *R, int *vflg)
{
    prcopt_t *opt=&rtk->opt;
    double bl,dr[3],posu[3],posr[3],didxi=0.0,didxj=0.0,*im;
    double *tropr,*tropu,*dtdxr,*dtdxu,*Ri,*Rj,freqi,freqj,*Hi=NULL,df;
    double refvar,minvar;
    int i,j,k,m,f,nv=0,nb[NFREQ*NSYS*2+16]={0},b=0,sysi,sysj,nf=NF(opt);
    int frq,code;

    trace(3,"ddres   : dt=%.4f ns=%d\n",dt,ns);

    /* bl=distance from base to rover, dr=x,y,z components */
    bl=baseline(x,rtk->rb,dr);
    /* translate ecef pos to geodetic pos */
    ecef2pos(x,posu); ecef2pos(rtk->rb,posr);

    Ri=mat(ns*nf*2+2,1); Rj=mat(ns*nf*2+2,1); im=mat(ns,1);
    tropu=mat(ns,1); tropr=mat(ns,1); dtdxu=mat(ns,3); dtdxr=mat(ns,3);

    /* zero out residual phase and code biases for all satellites */
    for (i=0;i<MAXSAT;i++) for (j=0;j<NFREQ;j++) {
        rtk->ssat[i].resp[j]=rtk->ssat[i].resc[j]=0.0;
    }
    /* compute factors of ionospheric and tropospheric delay
           - only used if kalman filter contains states for ION and TROP delays
           usually insignificant for short baselines (<10km)*/
    for (i=0;i<ns;i++) {
        if (opt->ionoopt==IONOOPT_EST) {
            im[i]=(ionmapf(posu,azel+iu[i]*2)+ionmapf(posr,azel+ir[i]*2))/2.0;
        }
        if (opt->tropopt>=TROPOPT_EST) {
            tropu[i]=prectrop(rtk->sol.time,posu,0,azel+iu[i]*2,opt,x,dtdxu+i*3);
            tropr[i]=prectrop(rtk->sol.time,posr,1,azel+ir[i]*2,opt,x,dtdxr+i*3);
        }
    }
    /* step through sat systems: m=0:gps/sbs,1:glo,2:gal,3:bds 4:qzs 5:irn*/
    for (m=0;m<6;m++) {

        /* step through phases/codes; under IFLC with >=3 freqs, keep IF_125/IF_12 and BDS (f2, faux) groups disjoint */
        for (f=opt->mode>PMODE_DGPS?0:nf;f<nf*2;f++)
        for (int ifm=0,nim=(opt->ionoopt==IONOOPT_IFLC&&opt->nf>=3)?2:1;ifm<nim;ifm++)
        for (int fg=0,nfg=(m==3&&opt->ionoopt==IONOOPT_IFLC&&opt->nf>=3)?3:1;fg<nfg;fg++)
        for (int ag=0,nag=(m==3&&opt->ionoopt==IONOOPT_IFLC&&opt->nf>=3&&ifm==0)?2:1;ag<nag;ag++) {
            static const int bds_f2_grps[3]={3,1,2};
            static const int bds_aux_grps[2]={2,1};
            int want_125=(ifm==0)?1:0;
            int want_f2=(nfg==3)?bds_f2_grps[fg]:0;
            int want_faux=(nag==2)?bds_aux_grps[ag]:0;
            frq=f%nf;code=f<nf?0:1;

            /* first choose minimum variance satellite without a slip */
            minvar=0.0;
            for (i=-1,j=0;j<ns;j++) {
                sysj=rtk->ssat[sat[j]-1].sys;

                if (!test_sys(sysj,m) || sysj==SYS_SBS) continue;
                if (nim==2&&(g_mw3.if125_ep[sat[j]-1]?1:0)!=want_125) continue;
                if (want_f2>0&&iflc_sat_f2(opt,sat[j])!=want_f2) continue;
                if (want_faux>0&&iflc_sat_faux(opt,sat[j])!=want_faux) continue;
                if (!validobs(iu[j],ir[j],f,nf,y)) continue;
                if (rtk->ssat[sat[j]-1].slip[frq]&LLI_SLIP) continue;
                if (rtk->ssat[sat[j]-1].lock[frq]<0) continue;

                refvar=varerr(sat[j],sysj,azel[1+iu[j]*2],azel[1+ir[j]*2],
                              rtk->ssat[sat[j]-1].snr_rover[frq],
                              rtk->ssat[sat[j]-1].snr_base[frq],
                              bl,dt,f,opt,&obs[iu[j]]);
                if (i<0||refvar<minvar) {
                    i=j;
                    minvar=refvar;
                }
            }

            /* fall back to a slipped satellite only if no clean reference exists */
            if (i<0) {
                minvar=0.0;
                for (j=0;j<ns;j++) {
                    sysj=rtk->ssat[sat[j]-1].sys;

                    if (!test_sys(sysj,m)||sysj==SYS_SBS) continue;
                    if (nim==2&&(g_mw3.if125_ep[sat[j]-1]?1:0)!=want_125) continue;
                    if (want_f2>0&&iflc_sat_f2(opt,sat[j])!=want_f2) continue;
                    if (want_faux>0&&iflc_sat_faux(opt,sat[j])!=want_faux) continue;
                    if (!validobs(iu[j],ir[j],f,nf,y)) continue;
            
                    refvar=varerr(sat[j],sysj,azel[1+iu[j]*2],azel[1+ir[j]*2],
                                  rtk->ssat[sat[j]-1].snr_rover[frq],
                                  rtk->ssat[sat[j]-1].snr_base[frq],
                                  bl,dt,f,opt,&obs[iu[j]]);
                    if (i<0||refvar<minvar) {
                        i=j;
                        minvar=refvar;
                    }
                }
            }
            if (i<0) continue;

            /* calculate double differences of residuals (code/phase) for each sat */
            for (j=0;j<ns;j++) {
                if (i==j) continue;  /* skip ref sat */
                sysi=rtk->ssat[sat[i]-1].sys;
                sysj=rtk->ssat[sat[j]-1].sys;
                freqi=freq[frq+iu[i]*nf];
                freqj=freq[frq+iu[j]*nf];
                if (freqi<=0.0||freqj<=0.0) continue;
                if (!test_sys(sysj,m)) continue;
                if (nim==2&&(g_mw3.if125_ep[sat[j]-1]?1:0)!=want_125) continue;
                if (want_f2>0&&iflc_sat_f2(opt,sat[j])!=want_f2) continue;
                if (want_faux>0&&iflc_sat_faux(opt,sat[j])!=want_faux) continue;
                if (!validobs(iu[j],ir[j],f,nf,y)) continue;

                if (H) {
                    Hi=H+nv*rtk->nx;
                    for (k=0;k<rtk->nx;k++) Hi[k]=0.0;
                }

                /* double-differenced measurements from 2 receivers and 2 sats in meters */
                v[nv]=(y[f+iu[i]*nf*2]-y[f+ir[i]*nf*2])-
                      (y[f+iu[j]*nf*2]-y[f+ir[j]*nf*2]);

                /* partial derivatives by rover position, combine unit vectors from two sats */
                if (H) {
                    for (k=0;k<3;k++) {
                        Hi[k]=-e[k+iu[i]*3]+e[k+iu[j]*3];  /* translation of innovation to position states */
                    }
                }
                if (opt->ionoopt==IONOOPT_EST) {
                    /* adjust double-differenced measurements by double-differenced ionospheric delay term */
                    didxi=(code?-1.0:1.0)*im[i]*SQR(FREQL1/freqi);
                    didxj=(code?-1.0:1.0)*im[j]*SQR(FREQL1/freqj);
                    v[nv]-=didxi*x[II(sat[i],opt)]-didxj*x[II(sat[j],opt)];
                    if (H) {
                        Hi[II(sat[i],opt)]= didxi;
                        Hi[II(sat[j],opt)]=-didxj;
                    }
                }
                if (opt->tropopt>=TROPOPT_EST) {
                    /* adjust double-differenced measurements by double-differenced tropospheric delay term */
                    v[nv]-=(tropu[i]-tropu[j])-(tropr[i]-tropr[j]);
                    for (k=0;k<(opt->tropopt<TROPOPT_ESTG?1:3);k++) {
                        if (!H) continue;
                        Hi[IT(0,opt)+k]= (dtdxu[k+i*3]-dtdxu[k+j*3]);
                        Hi[IT(1,opt)+k]=-(dtdxr[k+i*3]-dtdxr[k+j*3]);
                    }
                }
                if (opt->mode > PMODE_DGPS && !code) {
                    int ii = IB(sat[i], frq, opt);
                    int jj = IB(sat[j], frq, opt);
                    /* Adjust phase residual by double-differenced phase-bias term,
                          IB=look up index by sat&freq */
                    if (opt->ionoopt!=IONOOPT_IFLC) {
                        /* Phase-bias states are single-differenced so need to difference them */
                        v[nv]-=CLIGHT/freqi*x[ii]-CLIGHT/freqj*x[jj];
                        if (H) {
                            Hi[ii]= CLIGHT/freqi;
                            Hi[jj]=-CLIGHT/freqj;
                        }
                    }
                    else {
                        v[nv]-=x[ii]-x[jj];
                        if (H) {
                            Hi[ii]= 1.0;
                            Hi[jj]=-1.0;
                        }
                    }
                }


                /* adjust double-difference for glonass sats */
                if (sysi==SYS_GLO&&sysj==SYS_GLO) {
                    if (rtk->opt.glomodear==GLO_ARMODE_AUTOCAL && frq<NFREQGLO) {
                        /* auto-cal method */
                        df=(freqi-freqj)/(f==0?DFRQ1_GLO:DFRQ2_GLO);
                        v[nv]-=df*x[IL(frq,opt)];
                        if (H) Hi[IL(frq,opt)]=df;
                    }
                    else if (opt->ionoopt!=IONOOPT_IFLC && rtk->opt.glomodear==GLO_ARMODE_FIXHOLD && frq<NFREQGLO) {
                        /* fix-and-hold method */
                        double icb=rtk->ssat[sat[i]-1].icbias[frq]*CLIGHT/freqi - rtk->ssat[sat[j]-1].icbias[frq]*CLIGHT/freqj;
                        v[nv]-=icb;
                    }
                }

                /* adjust double-difference for sbas sats */
                if (sysj==SYS_SBS&&sysi==SYS_GPS) {
                    if (opt->ionoopt!=IONOOPT_IFLC && rtk->opt.glomodear==GLO_ARMODE_FIXHOLD && frq<NFREQ) {
                        /* fix-and-hold method */
                        double icb=rtk->ssat[sat[i]-1].icbias[frq]*CLIGHT/freqi - rtk->ssat[sat[j]-1].icbias[frq]*CLIGHT/freqj;
                        v[nv]-=icb;
                    }
                }

                /* save residuals */
                if (code) rtk->ssat[sat[j]-1].resp[frq]=v[nv];  /* pseudorange */
                else      rtk->ssat[sat[j]-1].resc[frq]=v[nv];  /* carrier phase */

                /* open up outlier threshold if one of the phase biases was just initialized */
                double threshadj = 1;
                if (opt->mode > PMODE_DGPS) {
                  // Open up outlier threshold if one of the phase biases was just initialized.
                  int ii = IB(sat[i], frq, opt);
                  int jj = IB(sat[j], frq, opt);
                  if (P[ii + rtk->nx * ii] == SQR(rtk->opt.std[0]) ||
                      P[jj + rtk->nx * jj] == SQR(rtk->opt.std[0]))
                    threshadj = 10;
                }
                /* if residual too large, flag as outlier */
                if (fabs(v[nv])>opt->maxinno[code]*threshadj) {
                    rtk->ssat[sat[j]-1].vsat[frq]=0;
                    rtk->ssat[sat[j]-1].rejc[frq]++;
                    errmsg(rtk,"outlier rejected (sat=%3d-%3d %s%d v=%.3f)\n",
                            sat[i],sat[j],code?"P":"L",frq+1,v[nv]);
                    continue;
                }

                /* single-differenced measurement error variances (m) */
                Ri[nv] = varerr(sat[i], sysi, azel[1+iu[i]*2], azel[1+ir[i]*2],
                                rtk->ssat[sat[i]-1].snr_rover[frq],
                                rtk->ssat[sat[i]-1].snr_base[frq],
                                bl,dt,f,opt,&obs[iu[i]]);
                Rj[nv] = varerr(sat[j], sysj, azel[1+iu[j]*2], azel[1+ir[j]*2],
                                rtk->ssat[sat[j]-1].snr_rover[frq],
                                rtk->ssat[sat[j]-1].snr_base[frq],
                                bl,dt,f,opt,&obs[iu[j]]);
                if (opt->ionoopt==IONOOPT_IFLC) {
                    Ri[nv]*=mw3_iflc_var_scale(opt,rtk,sat[i],nav,&obs[iu[i]]);
                    Rj[nv]*=mw3_iflc_var_scale(opt,rtk,sat[j],nav,&obs[iu[j]]);
                }
                /* increase variance if half cycle flags set */
                if (!code&&(obs[iu[i]].LLI[frq]&LLI_HALFC)) Ri[nv]+=0.01;
                if (!code&&(obs[iu[j]].LLI[frq]&LLI_HALFC)) Rj[nv]+=0.01;

                /* set valid data flags */
                if (opt->mode>PMODE_DGPS) {
                    // Only valid for AR if there is phase data.
                    if (!code) rtk->ssat[sat[i]-1].vsat[frq]=rtk->ssat[sat[j]-1].vsat[frq]=1;
                }
                else {
                    rtk->ssat[sat[i]-1].vsat[frq]=rtk->ssat[sat[j]-1].vsat[frq]=1;
                }

#ifdef TRACE
                double icb;
                if (opt->ionoopt==IONOOPT_IFLC) icb=0.0;
                else if (rtk->opt.glomodear==GLO_ARMODE_AUTOCAL)
                    icb=x[IL(frq,opt)];
                else
                    icb=rtk->ssat[sat[i]-1].icbias[frq]*CLIGHT/freqi -
                        rtk->ssat[sat[j]-1].icbias[frq]*CLIGHT/freqj;
                double xjj = 0.0, Pjj = 0.0;
                if (opt->mode>PMODE_DGPS) {
                    int jj = IB(sat[j], frq, &rtk->opt);
                    xjj = x[jj];
                    Pjj = P[jj + jj * rtk->nx];
                }
                trace(3,"sat=%3d-%3d %s%d v=%13.3f R=%9.6f %9.6f icb=%9.3f lock=%5d x=%9.3f P=%.3f\n",
                        sat[i],sat[j],code?"P":"L",frq+1,v[nv],Ri[nv],Rj[nv],icb,
                        rtk->ssat[sat[j]-1].lock[frq],xjj,Pjj);
#endif

                vflg[nv++]=(sat[i]<<16)|(sat[j]<<8)|((code?1:0)<<4)|(frq);
                nb[b]++;
            }
            b++;
        }
    }  /* end of system loop */

    /* baseline length constraint, for fixed distance between base and rover */
    if (rtk->opt.baseline[0]>0.0&&constbl(rtk,x,P,v,H,Ri,Rj,nv)) {
        vflg[nv++]=3<<4;
        nb[b++]++;
    }
    if (H) {trace(5,"H=\n"); tracemat(5,H,rtk->nx,nv,7,4);}

    /* double-differenced measurement error covariance */
    ddcov(nb,b,Ri,Rj,nv,R);

    free(Ri); free(Rj); free(im);
    free(tropu); free(tropr); free(dtdxu); free(dtdxr);

    return nv;
}

// Time-interpolation of residuals (for post-processing solutions)
//   time = rover time stamp
//   obs = pointer to first base observation for this epoch
//   y = pointer to base obs errors
static double intpres(gtime_t time, const obsd_t *obs, int n, const nav_t *nav, rtk_t *rtk,
                      double *y) {
  // Time delta between rover obs and current base obs.
  double tt = timediff(time, obs[0].time);
  trace(3, "intpres : n=%d tt=%.1f, epoch=%d\n", n, tt, rtk->epoch);
  // Use current base obs if first epoch or delta time between rover obs and
  // current base obs very small.
  if (rtk->intpres_nb == 0 || rtk->epoch == 0 || fabs(tt) < DTTOL) {
    rtk->intpres_nb = n;
    // Current base obs -> previous base obs.
    for (int i = 0; i < n; i++) rtk->intpres_obsb[i] = obs[i];
    return tt;
  }
  // Use current base obs if delta time between rover obs and previous base
  // obs too large or same as between current base and rover.  Time delta
  // between rover obs and previous base obs.
  double ttb = timediff(time, rtk->intpres_obsb[0].time);
  prcopt_t *opt = &rtk->opt;
  if (fabs(ttb) > opt->maxtdiff * 2.0 || ttb == tt) return tt;

  // Calculate sat positions for previous base obs.
  double rs[MAXOBS * 6], dts[MAXOBS * 2], var[MAXOBS];
  int svh[MAXOBS * 2];
  satposs(time, rtk->intpres_obsb, rtk->intpres_nb, nav, opt->sateph, rs, dts, var, svh);

  // Calculate [measured pseudorange - range] for previous base obs.
  double yb[MAXOBS * NFREQ * 2], e[MAXOBS * 3], azel[MAXOBS * 2], freq[MAXOBS * NFREQ];
  if (!zdres(1, rtk->intpres_obsb, rtk->intpres_nb, rs, dts, var, svh, nav, rtk->rb, opt, yb, e,
             azel, freq)) {
    return tt;
  }
  // Interpolate previous and current base obs.
  int nf = NF(opt);
  for (int i = 0; i < n; i++) {
    // Align previous sat to current sat.
    int j = 0;
    for (; j < rtk->intpres_nb; j++)
      if (rtk->intpres_obsb[j].sat == obs[i].sat) break;
    if (j >= rtk->intpres_nb) continue;
    // p=ptr to current obs error, q=ptr to prev obs error.
    // tt = delta time between rover and current base obs.
    // ttb = delta time between rover and previous base obs.
    double *p = y + i * nf * 2, *q = yb + j * nf * 2;
    for (int k = 0; k < nf * 2; k++, p++, q++) {
      if (*p == 0.0 || *q == 0.0 || (obs[i].LLI[k % nf] & LLI_SLIP) ||
          (rtk->intpres_obsb[j].LLI[k % nf] & LLI_SLIP))
        *p = 0.0;
      else
        // Calculate interpolated values.
        *p = (ttb * (*p) - tt * (*q)) / (ttb - tt);
    }
  }
  return fabs(ttb) < fabs(tt) ? ttb : tt;
}
/* index for single to double-difference transformation matrix (D') --------------------*/
static int ar_sat_ok(const rtk_t *rtk, int s, int f, int m, int sbs, const double *el_base)
{
    const ssat_t *ss=rtk->ssat+s;
    double el_r=(el_base&&el_base[s]>-PI)?el_base[s]:ss->azel[1];
    if (rtk->x[IB(s+1,f,&rtk->opt)]==0.0||!test_sys(ss->sys,m)||!ss->vsat[f]||
        ss->lock[f]<0||(ss->slip[f]&LLI_HALFC)||ss->azel[1]<rtk->opt.elmaskar||
        el_r<rtk->opt.elmaskar||(!sbs&&ss->sys==SYS_SBS)) return 0;
    if (rtk->opt.ionoopt==IONOOPT_IFLC) {
        const ambc_t *a=rtk->ambc+s;
        int f2=iflc_sat_f2(&rtk->opt,s+1);
        if ((ss->slip[f2]&LLI_HALFC)||!isfinite(a->LC[0])||!isfinite(a->LC[1])||!isfinite(a->LC[2])||a->LC[1]<=0.0||a->LC[2]<=0.0||
            fabs(a->LC[1]-a->LC[2])<1.0||mw_meanvar(a)<0.0||
            fabs(timediff(rtk->sol.time,a->epoch[0]))>120.0) return 0;
        if (rtk->opt.nf>=3&&g_mw3.rtk==rtk&&g_mw3.if_mode[s]==3) {
            int faux=iflc_sat_faux(&rtk->opt,s+1);
            if (faux<=0||(ss->slip[faux]&LLI_HALFC)||mw_ewl_meanvar(a)<0.0||
                fabs(timediff(rtk->sol.time,a->epoch[3]))>120.0) return 0;
        }
    }
    return 1;
}
static int ddidx(rtk_t *rtk, int *ix, int gps, int glo, int sbs, const double *el_base)
{
    int i,j,m,f,md,nmd,best,count,score,nb=0,nf=NF(&rtk->opt),nofix;
    for (i=0;i<MAXSAT;i++) for (f=0;f<NFREQ;f++) rtk->ssat[i].fix[f]=0;
    for (m=0;m<6;m++) {
        nofix=(m==0&&!gps)||(m==1&&!glo)||(m==3&&!rtk->opt.bdsmodear);
        if (rtk->opt.ionoopt==IONOOPT_IFLC&&m==1) nofix=1;
        nmd=(rtk->opt.ionoopt==IONOOPT_IFLC&&rtk->opt.nf>=3)?3:1;
        for (f=0;f<nf;f++) {
            for (i=0;i<MAXSAT;i++) {
                if (!test_sys(rtk->ssat[i].sys,m)||rtk->x[IB(i+1,f,&rtk->opt)]==0.0||!rtk->ssat[i].vsat[f]) continue;
                rtk->ssat[i].fix[f]=1;
            }
            if (nofix) continue;
            /* Under IFLC with >=3 freqs, build disjoint DD stars per (MW mode, IF mode, f2, faux)
             * so BDS-2/BDS-3 and L5/non-L5 sats remain usable without mixing receiver DCBs. */
            for (md=0;md<nmd;md++)
            for (int fg=0,nfg=(m==3&&nmd==3)?3:1;fg<nfg;fg++)
            for (int ag=0,nag=(m==3&&nmd==3&&md!=2)?2:1;ag<nag;ag++) {
                static const int bds_f2_grps[3]={3,1,2};
                static const int bds_aux_grps[2]={2,1};
                int target_mode=(md==2)?2:3;
                int target_if=(md==0)?3:2;
                int target_f2=(nfg==3)?bds_f2_grps[fg]:0;
                int target_faux=(nag==2)?bds_aux_grps[ag]:-1;
                double best_tie=-1e9;
                best=-1;score=-1;
                for (i=0;i<MAXSAT;i++) {
                    double tie=0.0;
                    if (!ar_sat_ok(rtk,i,f,m,sbs,el_base)) continue;
                    if (nmd==3&&(rtk->ambc[i].n[2]!=target_mode||g_mw3.if_mode[i]!=target_if)) continue;
                    if (target_f2>0&&g_mw3.if_f2[i]!=target_f2) continue;
                    if (target_faux>0&&g_mw3.if_faux[i]!=target_faux) continue;
                    count=0;
                    for (j=0;j<MAXSAT;j++) {
                        if (j==i||!ar_sat_ok(rtk,j,f,m,sbs,el_base)) continue;
                        if (nmd==3&&(rtk->ambc[j].n[2]!=target_mode||g_mw3.if_mode[j]!=target_if)) continue;
                        if (target_f2>0&&g_mw3.if_f2[j]!=target_f2) continue;
                        if (target_faux>0&&g_mw3.if_faux[j]!=target_faux) continue;
                        if (nmd==3&&target_if==3&&fabs(g_mw3.if_f3[i]-g_mw3.if_f3[j])>=1.0) continue;
                        if (rtk->opt.ionoopt!=IONOOPT_IFLC) count++;
                        else {
                            double mm=mw_pair_margin(rtk,i,j);
                            if (mm>0.0) { count++; tie+=mm; }
                        }
                    }
                    tie+=0.01*rtk->ssat[i].azel[1]*R2D;
                    if (count>score||(count==score&&tie>best_tie)) { best=i; score=count; best_tie=tie; }
                    if (rtk->opt.ionoopt!=IONOOPT_IFLC) break; /* retain upstream reference order */
                }
                if (best<0||score<=0) continue;
                rtk->ssat[best].fix[f]=2;
                for (j=0;j<MAXSAT;j++) {
                    if (j==best||!ar_sat_ok(rtk,j,f,m,sbs,el_base)) continue;
                    if (nmd==3&&(rtk->ambc[j].n[2]!=target_mode||g_mw3.if_mode[j]!=target_if)) continue;
                    if (target_f2>0&&g_mw3.if_f2[j]!=target_f2) continue;
                    if (target_faux>0&&g_mw3.if_faux[j]!=target_faux) continue;
                    if (nmd==3&&target_if==3&&fabs(g_mw3.if_f3[best]-g_mw3.if_f3[j])>=1.0) continue;
                    if (rtk->opt.ionoopt==IONOOPT_IFLC&&!mw_pair(rtk,best,j)) continue;
                    ix[nb*2]=IB(best+1,f,&rtk->opt);
                    ix[nb*2+1]=IB(j+1,f,&rtk->opt); nb++;
                    rtk->ssat[j].fix[f]=2;
                }
            }
        }
    }
    return nb;
}
/* translate double diff fixed phase-bias values to single diff fix phase-bias values */
static void restamb(rtk_t *rtk, const double *bias, const int *ix, int nb, double *xa)
{
    int i;
    for (i=0;i<rtk->nx;i++) xa[i]=rtk->x[i];
    for (i=0;i<rtk->na;i++) xa[i]=rtk->xa[i];
    /* Use the actual reference selected by ddidx, including a non-first sat. */
    for (i=0;i<nb;i++) xa[ix[2*i+1]]=xa[ix[2*i]]-bias[i];
}
/* hold integer ambiguity ----------------------------------------------------*/
static void holdamb(rtk_t *rtk, const double *xa, const double *el_base)
{
    double *v,*H,*R;
    int i,j,n,m,f,info,index[MAXSAT];
    int sat[MAXSAT],nb=rtk->nx-rtk->na,nv=0,ns=0,nf=NF(&rtk->opt);
    int used[MAXSAT]={0};
    double dd;
    
    trace(3,"holdamb :\n");

    v=mat(nb,1); H=zeros(nb,rtk->nx);

    for (m=0;m<6;m++) for (f=0;f<nf;f++)
    for (int md=0,nmd=(rtk->opt.ionoopt==IONOOPT_IFLC&&rtk->opt.nf>=3)?3:1;md<nmd;md++)
    for (int fg=0,nfg=(m==3&&nmd==3)?3:1;fg<nfg;fg++)
    for (int ag=0,nag=(m==3&&nmd==3&&md!=2)?2:1;ag<nag;ag++) {
        static const int bds_f2_grps[3]={3,1,2};
        static const int bds_aux_grps[2]={2,1};
        int target_mode=(md==2)?2:3;
        int target_if=(md==0)?3:2;
        int target_f2=(nfg==3)?bds_f2_grps[fg]:0;
        int target_faux=(nag==2)?bds_aux_grps[ag]:-1;

        for (n=i=0;i<MAXSAT;i++) {
            double el_r=(el_base&&el_base[i]>-PI)?el_base[i]:rtk->ssat[i].azel[1];
            if (!test_sys(rtk->ssat[i].sys,m)||rtk->ssat[i].fix[f]!=2||
                rtk->ssat[i].azel[1]<rtk->opt.elmaskhold||
                el_r<rtk->opt.elmaskhold||
                (nmd==3&&(rtk->ambc[i].n[2]!=target_mode||g_mw3.if_mode[i]!=target_if))||
                (target_f2>0&&g_mw3.if_f2[i]!=target_f2)||
                (target_faux>0&&g_mw3.if_faux[i]!=target_faux)||
                (nmd==3&&n>0&&target_if==3&&fabs(g_mw3.if_f3[sat[0]]-g_mw3.if_f3[i])>=1.0)||
                (nmd==3&&n>0&&!mw3_codes_match(rtk,sat[0],i,target_mode))) {
                continue;
            }
            index[n]=IB(i+1,f,&rtk->opt);
            sat[n++]=i;
        }
        if (n<2) continue; /* need at least two sats to form a double difference */
        /* mark and count unique sats actually used for hold */
        for (i=0;i<n;i++) {
            rtk->ssat[sat[i]].fix[f]=3; /* hold */
            if (!used[sat[i]]) {
                used[sat[i]]=1;
                ns++;
            }
        }
        /* use ambiguity resolution results to generate a set of pseudo-innovations
                to feed to kalman filter based on error between fixed and float solutions */
        for (i=1;i<n;i++) {
            /* phase-biases are single diff, so subtract errors to get
                 double diff: v(nv)=err(i)-err(0) */
            v[nv]=(xa[index[0]]-xa[index[i]])-(rtk->x[index[0]]-rtk->x[index[i]]);

            H[index[0]+nv*rtk->nx]= 1.0;
            H[index[i]+nv*rtk->nx]=-1.0;
            if (rtk->opt.ionoopt==IONOOPT_IFLC) {
                double scale=(rtk->ambc[sat[0]].LC[1]+rtk->ambc[sat[0]].LC[2])/CLIGHT;
                if (rtk->opt.nf>=3&&g_mw3.rtk==rtk&&g_mw3.if_mode[sat[0]]==3) {
                    double a125[3],lnl=0.0;
                    if (mw3_if125_coeffs(rtk->ambc[sat[0]].LC[1],rtk->ambc[sat[0]].LC[2],
                                         g_mw3.if_f3[sat[0]],a125,&lnl,NULL,NULL)&&lnl>0.0)
                        scale=1.0/lnl;
                }
                v[nv]*=scale;
                H[index[0]+nv*rtk->nx]*=scale;
                H[index[i]+nv*rtk->nx]*=scale;
            }
            nv++;
        }
    }
    /* return if less than min sats for hold (skip if fix&hold for GLONASS only) */
    if (rtk->opt.modear==ARMODE_FIXHOLD&&ns<rtk->opt.minholdsats) {
        trace(3,"holdamb: not enough sats to hold ambiguity (ns=%d min=%d nv=%d)\n",
              ns,rtk->opt.minholdsats,nv);
        free(v); free(H);
        return;
    }

    rtk->holdamb=1;  /* set flag to indicate hold has occurred */
    R=zeros(nv,nv);
    for (i=0;i<nv;i++) R[i+i*nv]=rtk->opt.varholdamb;

    /* update states with constraints */
    if ((info=filter(rtk->x,rtk->P,H,v,R,rtk->nx,nv))) {
        errmsg(rtk,"filter error (info=%d)\n",info);
    }
    free(R);free(v); free(H);

    /* skip glonass/sbs icbias update if not enabled  */
    if (rtk->opt.ionoopt==IONOOPT_IFLC||rtk->opt.glomodear!=GLO_ARMODE_FIXHOLD) return;

    /* Move fractional part of bias from phase-bias into ic bias for GLONASS sats (both in cycles) */
    for (f=0;f<nf;f++) {
        i=-1;
        for (j=nv=0;j<MAXSAT;j++) {
            /* check if valid GLONASS sat */
            if (test_sys(rtk->ssat[j].sys,1)&&rtk->ssat[j].vsat[f]&&rtk->ssat[j].lock[f]>=0) {
                if (i<0) {
                    i=j;  /* use first valid sat for reference sat */
                    index[nv++]=j;
                }
                else {  /* adjust the rest */
                    /* find phase-bias difference */
                    dd=rtk->x[IB(j+1,f,&rtk->opt)]-rtk->x[IB(i+1,f,&rtk->opt)];
                    dd=rtk->opt.gainholdamb*(dd-ROUND(dd));  /* throwout integer part of answer and multiply by filter gain */
                    rtk->x[IB(j+1,f,&rtk->opt)]-=dd;  /* remove fractional part from phase bias */
                    rtk->ssat[j].icbias[f]+=dd;       /* and move to IC bias */
                    index[nv++]=j;
                }
            }
        }
    }
    /* Move fractional part of bias from phase-bias into ic bias for SBAS sats (both in cycles) */
    for (f=0;f<nf;f++) {
        i=-1;
        for (j=nv=0;j<MAXSAT;j++) {
            /* check if valid GPS/SBS sat */
            if (test_sys(rtk->ssat[j].sys,0)&&rtk->ssat[j].vsat[f]&&rtk->ssat[j].lock[f]>=0) {
                if (i<0) {
                    i=j;  /* use first valid GPS sat for reference sat */
                    index[nv++]=j;
                }
                else {  /* adjust the SBS sats */
                    if (rtk->ssat[j].sys!=SYS_SBS) continue;
                    /* find phase-bias difference */
                    dd=rtk->x[IB(j+1,f,&rtk->opt)]-rtk->x[IB(i+1,f,&rtk->opt)];
                    dd=rtk->opt.gainholdamb*(dd-ROUND(dd));  /* throwout integer part of answer and multiply by filter gain */
                    rtk->x[IB(j+1,f,&rtk->opt)]-=dd;  /* remove fractional part from phase bias diff */
                    rtk->ssat[j].icbias[f]+=dd;       /* and move to IC bias */
                    index[nv++]=j;
                }
            }
        }
    }
}
/* solve symmetric 3x3 positive-definite system A * x = b via LDL^T ----------*/
static int ldlt3_solve(const double *A, const double *b, double *x)
{
    double a00=A[0], a10=0.5*(A[1]+A[3]), a20=0.5*(A[2]+A[6]);
    double a11=A[4], a21=0.5*(A[5]+A[7]), a22=A[8];
    double d0,d1,d2,l10,l20,l21,y0,y1,y2;

    if (!isfinite(a00)||!isfinite(a10)||!isfinite(a20)||
        !isfinite(a11)||!isfinite(a21)||!isfinite(a22)||
        !isfinite(b[0])||!isfinite(b[1])||!isfinite(b[2])) return 0;
    d0=a00;
    if (!(d0>1e-14)) return 0;
    l10=a10/d0;
    l20=a20/d0;
    d1=a11-l10*l10*d0;
    if (!(d1>1e-14)) return 0;
    l21=(a21-l20*l10*d0)/d1;
    d2=a22-l20*l20*d0-l21*l21*d1;
    if (!(d2>1e-14)) return 0;
    y0=b[0];
    y1=b[1]-l10*y0;
    y2=b[2]-l20*y0-l21*y1;
    y2/=d2; y1/=d1; y0/=d0;
    x[2]=y2;
    x[1]=y1-l21*x[2];
    x[0]=y0-l10*x[1]-l20*x[2];
    return isfinite(x[0])&&isfinite(x[1])&&isfinite(x[2]);
}
/* project symmetric 3x3 matrix to positive definite (eigenvalues >= min_eig) */
static void clamp_psd3(double *A, double min_eig)
{
    double M[3][3],V[3][3]={{1,0,0},{0,1,0},{0,0,1}},d[3];
    int it,p,q,i,j,clamped=0;

    for (i=0;i<3;i++) for (j=0;j<3;j++) M[i][j]=0.5*(A[i+j*3]+A[j+i*3]);
    for (it=0;it<25;it++) {
        double apq=fabs(M[0][1]);
        double app,aqq,mpq,tau,t,c,s;
        p=0; q=1;
        if (fabs(M[0][2])>apq) { apq=fabs(M[0][2]); p=0; q=2; }
        if (fabs(M[1][2])>apq) { apq=fabs(M[1][2]); p=1; q=2; }
        if (apq<=1e-18*(fabs(M[0][0])+fabs(M[1][1])+fabs(M[2][2])+1e-18)) break;
        app=M[p][p]; aqq=M[q][q]; mpq=M[p][q];
        tau=(aqq-app)/(2.0*mpq);
        t=(tau>=0.0?1.0:-1.0)/(fabs(tau)+sqrt(1.0+tau*tau));
        c=1.0/sqrt(1.0+t*t); s=t*c;
        M[p][p]=app-t*mpq; M[q][q]=aqq+t*mpq; M[p][q]=M[q][p]=0.0;
        for (i=0;i<3;i++) if (i!=p&&i!=q) {
            double mip=M[i][p],miq=M[i][q];
            M[i][p]=M[p][i]=c*mip-s*miq;
            M[i][q]=M[q][i]=s*mip+c*miq;
        }
        for (i=0;i<3;i++) {
            double vip=V[i][p],viq=V[i][q];
            V[i][p]=c*vip-s*viq;
            V[i][q]=s*vip+c*viq;
        }
    }
    for (i=0;i<3;i++) {
        d[i]=M[i][i];
        if (!isfinite(d[i])||d[i]<min_eig) { d[i]=min_eig; clamped=1; }
    }
    if (!clamped) {
        for (i=0;i<3;i++) for (j=0;j<3;j++) A[i+j*3]=0.5*(A[i+j*3]+A[j+i*3]);
        return;
    }
    for (i=0;i<3;i++) for (j=0;j<3;j++) {
        A[i+j*3]=V[i][0]*d[0]*V[j][0]+V[i][1]*d[1]*V[j][1]+V[i][2]*d[2]*V[j][2];
    }
}
/* scale fixed position covariance by fix-float consistency -----------------*/
static void apply_fix_cov_consistency(rtk_t *rtk, const double *y,
                                      const double *db, const double *Qab,
                                      const double *QQ, int na, int nb,
                                      double s0)
{
    static const double chi2_3_999=16.266023;
    static const double min_var=1e-10; /* (0.01 mm)^2 floor against negative Pa */
    double misfit_db=0.0,misfit,scale,dcov[9],jump[3],dinv_j[3],pa_tmp[9];
    double pos_nis=0.0;
    int i,j,k,nis_ok=0,add_jump=0;

    if (na<3||nb<=0) return;
    for (j=0;j<3;j++) for (i=0;i<3;i++) {
        double p0=0.5*(rtk->Pa[i+j*na]+rtk->Pa[j+i*na]);
        if (!isfinite(p0)) return;
        pa_tmp[i+j*3]=p0;
    }
    clamp_psd3(pa_tmp,min_var);

    for (i=0;i<nb;i++) misfit_db+=y[i]*db[i];
    if (isfinite(misfit_db)&&misfit_db>=0.0) misfit=misfit_db/(double)nb;
    else if (isfinite(s0)&&s0>=0.0) misfit=s0/(double)nb;
    else {
        for (j=0;j<3;j++) for (i=0;i<3;i++) rtk->Pa[i+j*na]=pa_tmp[i+j*3];
        return;
    }
    if (!isfinite(misfit)) {
        for (j=0;j<3;j++) for (i=0;i<3;i++) rtk->Pa[i+j*na]=pa_tmp[i+j*3];
        return;
    }

    for (i=0;i<3;i++) {
        jump[i]=rtk->xa[i]-rtk->x[i];
        if (!isfinite(jump[i])) {
            for (j=0;j<3;j++) for (i=0;i<3;i++) rtk->Pa[i+j*na]=pa_tmp[i+j*3];
            return;
        }
    }
    for (j=0;j<3;j++) for (i=0;i<3;i++) {
        double acc=0.0;
        for (k=0;k<nb;k++) acc+=QQ[i+k*na]*Qab[j+k*na];
        dcov[i+j*3]=acc;
    }
    if (ldlt3_solve(dcov,jump,dinv_j)) {
        double nv=jump[0]*dinv_j[0]+jump[1]*dinv_j[1]+jump[2]*dinv_j[2];
        if (isfinite(nv)) {
            pos_nis=nv>0.0?nv:0.0;
            nis_ok=1;
        }
    }
    scale=misfit>1.0?misfit:1.0;
    add_jump=nis_ok&&pos_nis>chi2_3_999;
    for (j=0;j<3;j++) for (i=0;i<3;i++) {
        double pij=pa_tmp[i+j*3]*scale+(add_jump?jump[i]*jump[j]:0.0);
        if (!isfinite(pij)) return;
        pa_tmp[i+j*3]=pij;
    }
    for (j=0;j<3;j++) for (i=0;i<3;i++) rtk->Pa[i+j*na]=pa_tmp[i+j*3];
    if (scale>1.0||add_jump) {
        trace(3,"resamb : fix cov consistency scale=%.2f nis=%.2f jump=%d\n",
              scale,pos_nis,add_jump);
    }
}
/* resolve integer ambiguity by LAMBDA ---------------------------------------*/
static int resamb_LAMBDA(rtk_t *rtk, double *bias, double *xa,int gps,int glo,int sbs,
                         const double *el_base)
{
    prcopt_t *opt=&rtk->opt;
    int i,j,nb,nb1,info,nx=rtk->nx,na=rtk->na;
    double *DP,*y,*b,*db,*Qb,*Qab,*QQ,s[2];
    int *ix;
    double coeff[3];

    trace(3,"resamb_LAMBDA : nx=%d\n",nx);

    rtk->sol.ratio=0.0;
    rtk->nb_ar=0;
    /* Create index of single to double-difference transformation matrix (D')
          used to translate phase biases to double difference */
    ix=imat(nx,2);
    nb=ddidx(rtk,ix,gps,glo,sbs,el_base);

    /* count unique sats used for AR on at least one frequency */
    int ns=0,f;
    for (i=0;i<MAXSAT;i++) {
        for (f=0;f<NF(opt);f++) {
            if (rtk->ssat[i].fix[f]==2) {
                ns++;
                break;
            }
        }
    }
    if (nb<=0||ns<opt->minfixsats) {
        errmsg(rtk,"not enough valid sats for AR: ns=%d min=%d\n",
               ns,opt->minfixsats);
        free(ix);
        return -1; /* flag abort */
    }
    rtk->nb_ar=nb;
    /* nx=# of float states, na=# of fixed states, nb=# of double-diff phase biases */
    y=mat(nb,1); DP=mat(nb,nx-na); b=mat(nb,2); db=mat(nb,1); Qb=mat(nb,nb);
    Qab=mat(na,nb); QQ=mat(na,nb);
    double *lam_nl=NULL,*alpha_wl=NULL,*n_wl=NULL,*alpha_ewl=NULL,*n_ewl=NULL;
    if (opt->ionoopt==IONOOPT_IFLC) {
        lam_nl=mat(nb,1); alpha_wl=mat(nb,1); n_wl=mat(nb,1);
        alpha_ewl=zeros(nb,1); n_ewl=zeros(nb,1);
    }

    /* phase-bias covariance (Qb) and real-parameters to bias covariance (Qab) */
    /* y=D*xc, Qb=D*Qc*D', Qab=Qac*D' */
    for (i=0;i<nb;i++) {
        y[i]=rtk->x[ix[i*2]]-rtk->x[ix[i*2+1]];
    }
    for (j=0;j<nx-na;j++) for (i=0;i<nb;i++) {
        DP[i+j*nb]=rtk->P[ix[i*2]+(na+j)*nx]-rtk->P[ix[i*2+1]+(na+j)*nx];
    }
    for (j=0;j<nb;j++) for (i=0;i<nb;i++) {
        Qb[i+j*nb]=DP[i+(ix[j*2]-na)*nb]-DP[i+(ix[j*2+1]-na)*nb];
    }
    for (j=0;j<nb;j++) for (i=0;i<na;i++) {
        Qab[i+j*na]=rtk->P[i+ix[j*2]*nx]-rtk->P[i+ix[j*2+1]*nx];
    }
    if (opt->ionoopt==IONOOPT_IFLC) {
        /* Melbourne-Wubbena Wide-lane (L5) + Narrow-lane (L3) transformation */
        for (i=0;i<nb;i++) {
            int sref=ix[i*2]-na;
            int sj=ix[i*2+1]-na;
            double f1=rtk->ambc[sref].LC[1];
            double f2=rtk->ambc[sref].LC[2];
            n_wl[i]=ROUND(rtk->ambc[sref].LC[0]-rtk->ambc[sj].LC[0]);
            if (opt->nf>=3&&g_mw3.rtk==rtk&&g_mw3.if_mode[sref]==3&&g_mw3.if_mode[sj]==3) {
                double a125[3];
                if (!mw3_if125_coeffs(f1,f2,g_mw3.if_f3[sref],a125,&lam_nl[i],&alpha_wl[i],&alpha_ewl[i])) {
                    lam_nl[i]=CLIGHT/(f1+f2);
                    alpha_wl[i]=CLIGHT*f2/(SQR(f1)-SQR(f2));
                    alpha_ewl[i]=0.0; n_ewl[i]=0.0;
                }
                else {
                    n_ewl[i]=ROUND(rtk->ambc[sref].LCv[2]-rtk->ambc[sj].LCv[2]);
                }
            }
            else {
                lam_nl[i]=CLIGHT/(f1+f2);
                alpha_wl[i]=CLIGHT*f2/(SQR(f1)-SQR(f2));
                alpha_ewl[i]=0.0; n_ewl[i]=0.0;
            }
            y[i]=(y[i]-alpha_wl[i]*n_wl[i]-alpha_ewl[i]*n_ewl[i])/lam_nl[i];
        }
        for (j=0;j<nb;j++) for (i=0;i<nb;i++) {
            Qb[i+j*nb]/=(lam_nl[i]*lam_nl[j]);
        }
        for (j=0;j<nb;j++) for (i=0;i<na;i++) {
            Qab[i+j*na]/=lam_nl[j];
        }
    }

#ifdef TRACE
    double QQb[MAXSAT];
    for (i=0;i<nb;i++) QQb[i]=1000*Qb[i+i*nb];
    trace(3,"N(0)=     "); tracemat(3,y,1,nb,7,2);
    trace(3,"Qb*1000=  "); tracemat(3,QQb,1,nb,7,4);
#endif

    /* lambda/mlambda integer least-square estimation */
    /* return best integer solutions */
    /* b are best integer solutions, s are residuals */
    if (!(info=lambda(nb,2,y,Qb,b,s))) {
        trace(3,"N(1)=     "); tracemat(3,b   ,1,nb,7,2);
        trace(3,"N(2)=     "); tracemat(3,b+nb,1,nb,7,2);

        rtk->sol.ratio=s[0]>0?(float)(s[1]/s[0]):0.0f;
        if (rtk->sol.ratio>999.9) rtk->sol.ratio=999.9f;

        /* adjust AR ratio based on # of sats, unless minAR==maxAR */
        if (opt->thresar[5]!=opt->thresar[6]) {
            nb1=nb<50?nb:50; /* poly only fitted for upto 50 sat pairs */
            /* generate poly coeffs based on nominal AR ratio */
            for ((i=0);i<3;i++) {
                 coeff[i] = ar_poly_coeffs[i][0];
                 for ((j=1);j<5;j++)
                    coeff[i] = coeff[i]*opt->thresar[0]+ar_poly_coeffs[i][j];
            }
            /* generate adjusted AR ratio based on # of sat pairs */
            rtk->sol.thres = (float)coeff[0];
            for (i=1;i<3;i++) {
                rtk->sol.thres = (float)(rtk->sol.thres*1.0/(nb1+1.0)+coeff[i]);
            }
            rtk->sol.thres = (float)MIN(MAX(rtk->sol.thres,opt->thresar[5]),opt->thresar[6]);
        } else
            rtk->sol.thres=(float)opt->thresar[0];
        /* validation by popular ratio-test of residuals*/
        if (s[0]<=0.0||s[1]/s[0]>=rtk->sol.thres) {

            /* init non phase-bias states and covariances with float solution values */
            /* transform float to fixed solution (xa=x-Qab*Qb\(b0-b)) */
            for (i=0;i<na;i++) {
                rtk->xa[i]=rtk->x[i];
                for (j=0;j<na;j++) rtk->Pa[i+j*na]=rtk->P[i+j*nx];
            }
            /* y = differences between float and fixed dd phase-biases
               bias = fixed dd phase-biases   */
            for (i=0;i<nb;i++) {
                if (opt->ionoopt==IONOOPT_IFLC) {
                    bias[i]=lam_nl[i]*b[i]+alpha_wl[i]*n_wl[i]+alpha_ewl[i]*n_ewl[i];
                }
                else {
                    bias[i]=b[i];
                }
                y[i]-=b[i];
            }
            /* adjust non phase-bias states and covariances using fixed solution values */
            if (!matinv(Qb,nb)) {  /* returns 0 if inverse successful */
                /* rtk->xa = rtk->x-Qab*Qb^-1*(b0-b) */
                matmul("NN",nb,1,nb,Qb ,y,db); /* db = Qb^-1*(b0-b) */
                matmulm("NN",na,1,nb,Qab,db,rtk->xa); /* rtk->xa = rtk->x-Qab*db */
                
                /* rtk->Pa=rtk->P-Qab*Qb^-1*Qab') */
                /* covariance of fixed solution (Qa=Qa-Qab*Qb^-1*Qab') */
                matmul("NN",na,nb,nb,Qab,Qb ,QQ);  /* QQ = Qab*Qb^-1 */
                matmulm("NT",na,na,nb,QQ ,Qab,rtk->Pa); /* rtk->Pa = rtk->P-QQ*Qab' */
                apply_fix_cov_consistency(rtk,y,db,Qab,QQ,na,nb,s[0]);
                
                trace(3,"resamb : validation ok (nb=%d ratio=%.2f thresh=%.2f s=%.2f/%.2f)\n",
                      nb,s[0]==0.0?0.0:s[1]/s[0],rtk->sol.thres,s[0],s[1]);

                /* translate double diff fixed phase-bias values to single diff
                fix phase-bias values, result in xa */
                restamb(rtk,bias,ix,nb,xa);
            }
            else nb=0;
        }
        else { /* validation failed */
            errmsg(rtk,"ambiguity validation failed (nb=%d ratio=%.2f thresh=%.2f s=%.2f/%.2f)\n",
                   nb,s[1]/s[0],rtk->sol.thres,s[0],s[1]);
            nb=0;
        }
    }
    else {
        errmsg(rtk,"lambda error (info=%d)\n",info);
        nb=0;
    }
    free(ix);
    free(y); free(DP); free(b); free(db); free(Qb); free(Qab); free(QQ);
    if (lam_nl) { free(lam_nl); free(alpha_wl); free(n_wl); free(alpha_ewl); free(n_ewl); }

    return nb; /* number of ambiguities */
}

/* per-thread confirmation state for leave-one-out partial AR ----------------*/
#define LO_DT_HIST 7
typedef struct {
    const rtk_t *rtk;
    int valid;
    int mode;
    int dir;
    int last_epoch;
    gtime_t last_sol_time;
    double dt_hist[LO_DT_HIST];
    int dt_cnt;
    int dt_pos;
    double nom_dt;
    gtime_t since;
    gtime_t last;
    double corr[3];
} lo_confirm_t;

static THREADLOCAL lo_confirm_t g_lo_confirm = {0};

static double lo_dt_median(const lo_confirm_t *c)
{
    double tmp[LO_DT_HIST],v;
    int i,j,n=c->dt_cnt;
    if (n<=0) return 0.0;
    for (i=0;i<n;i++) tmp[i]=c->dt_hist[i];
    for (i=1;i<n;i++) {
        v=tmp[i];
        for (j=i-1;j>=0&&tmp[j]>v;j--) tmp[j+1]=tmp[j];
        tmp[j+1]=v;
    }
    return (n&1)?tmp[n/2]:0.5*(tmp[n/2-1]+tmp[n/2]);
}

static void lo_confirm_track_epoch(const rtk_t *rtk)
{
    double dt_step;
    int dir=0;

    if (rtk->epoch<=1||g_lo_confirm.rtk!=rtk||g_lo_confirm.mode!=rtk->opt.mode||
        rtk->epoch<=g_lo_confirm.last_epoch) {
        memset(&g_lo_confirm,0,sizeof(g_lo_confirm));
        g_lo_confirm.rtk=rtk;
        g_lo_confirm.mode=rtk->opt.mode;
        g_lo_confirm.last_epoch=rtk->epoch;
        g_lo_confirm.last_sol_time=rtk->sol.time;
        return;
    }
    dt_step=timediff(rtk->sol.time,g_lo_confirm.last_sol_time);
    if (dt_step>0.0) dir=1;
    else if (dt_step<0.0) dir=-1;
    if (g_lo_confirm.dir!=0&&dir!=0&&dir!=g_lo_confirm.dir) {
        g_lo_confirm.valid=0;
        g_lo_confirm.nom_dt=0.0;
        g_lo_confirm.dt_cnt=0;
        g_lo_confirm.dt_pos=0;
    }
    if (dir!=0) g_lo_confirm.dir=dir;
    /* Update rolling median nominal interval from normal steps (ignore gaps > 60s) */
    if (fabs(dt_step)>0.0&&fabs(dt_step)<=60.0) {
        g_lo_confirm.dt_hist[g_lo_confirm.dt_pos]=fabs(dt_step);
        g_lo_confirm.dt_pos=(g_lo_confirm.dt_pos+1)%LO_DT_HIST;
        if (g_lo_confirm.dt_cnt<LO_DT_HIST) g_lo_confirm.dt_cnt++;
        g_lo_confirm.nom_dt=lo_dt_median(&g_lo_confirm);
    }
    g_lo_confirm.last_epoch=rtk->epoch;
    g_lo_confirm.last_sol_time=rtk->sol.time;
}

/* leave-one-out partial AR when full AR fails -------------------------------*/
static int resamb_leave_one_out(rtk_t *rtk, double *bias, double *xa,
                                int gps, int glo, int sbs, int nf,
                                const double *el_base)
{
    static const double disagree_m=0.05;
    static const double confirm_s=1.0;
    int saved_lock[MAXSAT][NFREQ];
    unsigned char saved_fix[MAXSAT][NFREQ];
    int cands[MAXSAT],nc=0,best_s=0,best_nb=0,pass_cnt=0,nb=0;
    int *ix_tmp,s,f,ci,pi,pj,disagree=0,min_drop;
    float orig_ratio=rtk->sol.ratio,orig_thres=rtk->sol.thres;
    float best_ratio=-1.0f;
    int orig_nb_ar=rtk->nb_ar;
    double best_xa[3]={0},pass_xa[MAXSAT][3];

    for (s=0;s<MAXSAT;s++) {
        for (f=0;f<NFREQ;f++) {
            saved_lock[s][f]=rtk->ssat[s].lock[f];
            saved_fix[s][f]=rtk->ssat[s].fix[f];
        }
    }
    ix_tmp=imat(rtk->nx,2);
    ddidx(rtk,ix_tmp,gps,glo,sbs,el_base);
    free(ix_tmp);
    for (s=0;s<MAXSAT;s++) {
        for (f=0;f<nf;f++) {
            if (rtk->ssat[s].fix[f]==2) { cands[nc++]=s+1; break; }
        }
    }
    /* Respect mindropsats AND guarantee at least minfixsats remain after dropping 1 sat */
    min_drop=rtk->opt.mindropsats>0?rtk->opt.mindropsats:0;
    if (nc<min_drop||nc-1<rtk->opt.minfixsats) {
        g_lo_confirm.valid=0;
        goto restore_fail;
    }

    for (ci=0;ci<nc;ci++) {
        int cand=cands[ci],lk_bak[NFREQ],nbt;
        float rt,th;
        for (f=0;f<nf;f++) {
            lk_bak[f]=rtk->ssat[cand-1].lock[f];
            rtk->ssat[cand-1].lock[f]=-1;
        }
        nbt=resamb_LAMBDA(rtk,bias,xa,gps,glo,sbs,el_base);
        rt=rtk->sol.ratio;
        th=rtk->sol.thres;
        if (nbt>1&&rt>=th) {
            if (pass_cnt<MAXSAT) {
                pass_xa[pass_cnt][0]=rtk->xa[0];
                pass_xa[pass_cnt][1]=rtk->xa[1];
                pass_xa[pass_cnt][2]=rtk->xa[2];
                pass_cnt++;
            }
            if (rt>best_ratio) {
                best_ratio=rt;
                best_s=cand;
                best_nb=nbt;
                best_xa[0]=rtk->xa[0];
                best_xa[1]=rtk->xa[1];
                best_xa[2]=rtk->xa[2];
            }
        }
        for (f=0;f<nf;f++) rtk->ssat[cand-1].lock[f]=lk_bak[f];
    }
    if (best_nb<=1||best_s<=0) {
        g_lo_confirm.valid=0;
        goto restore_fail;
    }

    /* All-pairs check: refuse fix if ANY two passing subsets disagree by >5 cm */
    for (pi=0;pi<pass_cnt&&!disagree;pi++) {
        for (pj=pi+1;pj<pass_cnt;pj++) {
            double dx=pass_xa[pi][0]-pass_xa[pj][0];
            double dy=pass_xa[pi][1]-pass_xa[pj][1];
            double dz=pass_xa[pi][2]-pass_xa[pj][2];
            if (dx*dx+dy*dy+dz*dz>disagree_m*disagree_m) {
                disagree=1;
                break;
            }
        }
    }
    if (disagree) {
        trace(3,"AR leave-out: subsets disagree (>%.2fm)\n",disagree_m);
        g_lo_confirm.valid=0;
        goto restore_fail;
    }
    /* Require consistent correction across >=1s using prior nominal dt (never post-gap tt) */
    {
        double corr[3]={best_xa[0]-rtk->x[0],best_xa[1]-rtk->x[1],best_xa[2]-rtk->x[2]};
        double max_gap=g_lo_confirm.nom_dt>1.0?1.5*g_lo_confirm.nom_dt:1.5;
        if (!g_lo_confirm.valid||
            fabs(timediff(rtk->sol.time,g_lo_confirm.last))>max_gap||
            sqrt(SQR(corr[0]-g_lo_confirm.corr[0])+
                 SQR(corr[1]-g_lo_confirm.corr[1])+
                 SQR(corr[2]-g_lo_confirm.corr[2]))>disagree_m) {
            g_lo_confirm.since=rtk->sol.time;
            g_lo_confirm.valid=1;
        }
        g_lo_confirm.corr[0]=corr[0];
        g_lo_confirm.corr[1]=corr[1];
        g_lo_confirm.corr[2]=corr[2];
        g_lo_confirm.last=rtk->sol.time;
        if (fabs(timediff(rtk->sol.time,g_lo_confirm.since))<confirm_s-1e-3) {
            trace(3,"AR leave-out: awaiting confirmation (sat=%d ratio=%.2f)\n",
                  best_s,best_ratio);
            goto restore_fail;
        }
    }
    /* Recompute winning subset cleanly, then restore satellite lock counts */
    for (f=0;f<nf;f++) rtk->ssat[best_s-1].lock[f]=-1;
    nb=resamb_LAMBDA(rtk,bias,xa,gps,glo,sbs,el_base);
    for (s=0;s<MAXSAT;s++) {
        for (f=0;f<NFREQ;f++) rtk->ssat[s].lock[f]=saved_lock[s][f];
    }
    if (nb>1) {
        trace(3,"AR leave-out: accepted excluding sat=%d (nb=%d ratio=%.2f)\n",
              best_s,nb,rtk->sol.ratio);
        return nb;
    }
    g_lo_confirm.valid=0;

restore_fail:
    for (s=0;s<MAXSAT;s++) {
        for (f=0;f<NFREQ;f++) {
            rtk->ssat[s].lock[f]=saved_lock[s][f];
            rtk->ssat[s].fix[f]=saved_fix[s][f];
        }
    }
    rtk->sol.ratio=orig_ratio;
    rtk->sol.thres=orig_thres;
    rtk->nb_ar=orig_nb_ar;
    return 0;
}
/* resolve integer ambiguity by LAMBDA using partial fix techniques and multiple attempts -----------------------*/
static int manage_amb_LAMBDA(rtk_t *rtk, double *bias, double *xa, const int *sat,
                             int nf, int ns, const double *el_base)
{
    int gps1=-1,glo1=-1,sbas1=-1,gps2,glo2,sbas2,nb,rerun,dly;

    /* calc position variance, will skip AR if too high to avoid false fix */
    double posvar = 0;
    for (int i=0;i<3;i++) posvar+=rtk->P[i+i*rtk->nx];
    posvar/=3.0; /* maintain compatibility with previous code */

    trace(3,"posvar=%.6f\n",posvar);
    trace(3,"prevRatios= %.3f %.3f\n",rtk->sol.prev_ratio1,rtk->sol.prev_ratio2);
    trace(3,"num ambiguities used last AR: %d\n",rtk->nb_ar);

    lo_confirm_track_epoch(rtk);

    /* skip AR if don't meet criteria */
    if (rtk->opt.mode<=PMODE_DGPS||rtk->opt.modear==ARMODE_OFF||
        rtk->opt.thresar[0]<1.0||posvar>rtk->opt.thresar[1]) {
        trace(3,"Skip AR\n");
        g_lo_confirm.valid=0;
        rtk->sol.ratio=0.0;
        rtk->sol.prev_ratio1=rtk->sol.prev_ratio2=0.0;
        rtk->nb_ar=0;
        return 0;
    }
    // If no fix on previous sample and enough sats, exclude next sat in list.
    int lockc[NFREQ]={0},excsat=0,nbsat=0;
    for (int i=0;i<ns;i++) {
      for (int f=0;f<nf;f++) {
        if (rtk->ssat[sat[i]-1].fix[f]==2) {
          nbsat++;
          break;
        }
      }
    }
    if (0&&rtk->sol.prev_ratio2<rtk->sol.thres&&nbsat>=rtk->opt.mindropsats) {
      // Find the position of the last excluded sat.
      int i = 0;
      if (rtk->excsat != 0) {
        for (; i < ns; i++) {
          if (rtk->excsat == sat[i]) {
            i++;
            break;
          }
        }
        // If not found then restart from the first sat.
        if (i >= ns) i = 0;
      }
      // Find the next sat used last time for AR.
      for (; i < ns; i++) {
        for (int f = 0; f < nf; f++) {
          double el_r=(el_base&&el_base[sat[i]-1]>-PI)?el_base[sat[i]-1]:rtk->ssat[sat[i]-1].azel[1];
          if (rtk->ssat[sat[i] - 1].vsat[f] && rtk->ssat[sat[i] - 1].lock[f] >= 0 &&
              rtk->ssat[sat[i] - 1].azel[1] >= rtk->opt.elmin &&
              el_r >= rtk->opt.elmin) {
            excsat = sat[i];
            break;
          }
        }
        if (excsat) break;
      }
      if (excsat) {
        for (int f = 0; f < nf; f++) {
          lockc[f] = rtk->ssat[excsat - 1].lock[f]; // Save lock count.
          // Remove sat from AR long enough to enable hold if stays fixed.
          rtk->ssat[excsat - 1].lock[f] = -rtk->nb_ar;
        }
        trace(3, "AR: exclude sat %d\n", excsat);
      }
      rtk->excsat = excsat;
    }

    /* for inital ambiguity resolution attempt, include all enabled sats */
    gps1=1;    /* always enable gps for initial pass */
    /* enable GLO AR if configured and FIXHOLD has acquired hold */
    glo1 = (rtk->opt.navsys & SYS_GLO) &&
       rtk->opt.glomodear != GLO_ARMODE_OFF &&
       (rtk->opt.glomodear != GLO_ARMODE_FIXHOLD || rtk->holdamb);
    sbas1=(rtk->opt.navsys&SYS_GLO)?glo1:((rtk->opt.navsys&SYS_SBS)?1:0);
    /* first attempt to resolve ambiguities */
    nb=resamb_LAMBDA(rtk,bias,xa,gps1,glo1,sbas1,el_base);
    float ratio1=rtk->sol.ratio;
    /* reject bad satellites if AR filtering enabled */
    if (rtk->opt.arfilter) {
        rerun=0;
        /* if results are much poorer than previous epoch or dropped below ar ratio thresh, remove new sats */
        if (nb>=0 && rtk->sol.prev_ratio2>=rtk->sol.thres && ((rtk->sol.ratio<rtk->sol.thres) ||
            (rtk->sol.ratio<rtk->opt.thresar[0]*1.1 && rtk->sol.ratio<rtk->sol.prev_ratio1/2.0))) {
            trace(3,"low ratio: check for new sat\n");
            dly=2;
            for (int i=0;i<ns;i++) for (int f=0;f<nf;f++) {
                if (rtk->ssat[sat[i]-1].fix[f]!=2) continue;
                /* check for new sats */
                if (rtk->ssat[sat[i]-1].lock[f]==0) {
                    trace(3,"remove sat %d:%d lock=%d\n",sat[i],f,rtk->ssat[sat[i]-1].lock[f]);
                    rtk->ssat[sat[i]-1].lock[f]=-rtk->opt.minlock-dly;  /* delay use of this sat with stagger */
                    dly+=2;  /* stagger next try of new sats */
                    rerun=1;
                }
            }
        }
        /* rerun if filter removed any sats */
        if (rerun) {
            trace(3,"rerun AR with new sats removed\n");
            /* try again with new sats removed */
            nb=resamb_LAMBDA(rtk,bias,xa,gps1,glo1,sbas1,el_base);
        }
    }
    rtk->sol.prev_ratio1=ratio1;


    /* if fix-and-hold gloarmode enabled, re-run AR with final gps/glo settings if differ from above */
    if ((rtk->opt.navsys&SYS_GLO) && rtk->opt.glomodear==GLO_ARMODE_FIXHOLD && rtk->sol.ratio<rtk->sol.thres) {
        glo2=sbas2=0;
        /* turn off gpsmode if not enabled and got good fix (used for debug and eval only) */
        gps2=rtk->opt.gpsmodear==0&&rtk->sol.ratio>=rtk->sol.thres?0:1;

        /* if modes changed since initial AR run or haven't run yet,re-run with new modes */
        if (glo1!=glo2||gps1!=gps2)
            nb=resamb_LAMBDA(rtk,bias,xa,gps2,glo2,sbas2,el_base);
    }
    /* Restore excluded sat if still no fix or significant increase in ar ratio */
    if (excsat && (rtk->sol.ratio < rtk->sol.thres) &&
        (rtk->sol.ratio < (1.5 * rtk->sol.prev_ratio2))) {
      for (int f = 0; f < nf; f++) rtk->ssat[excsat - 1].lock[f] = lockc[f];
      trace(3, "AR: restore sat %d\n", excsat);
    }

    if (nb<=0) {
        nb=resamb_leave_one_out(rtk,bias,xa,gps1,glo1,sbas1,nf,el_base);
    }
    else {
        g_lo_confirm.valid=0;
    }

    rtk->sol.prev_ratio1=ratio1>0?ratio1:rtk->sol.ratio;
    rtk->sol.prev_ratio2=rtk->sol.ratio;

    return nb;
}

/* validation of solution ----------------------------------------------------*/
static int valpos(rtk_t *rtk, const double *v, const double *R, const int *vflg,
                  int nv, double thres, int strict)
{
    double fact=thres*thres;
    int i,stat=nv>0,sat1,sat2,type,freq,bad_num;
    char *stype;

    trace(3,"valpos  : nv=%d thres=%.1f strict=%d\n",nv,thres,strict);

    /* post-fit residual test */
    for (i=0;i<nv;i++) {
        type=(vflg[i]>> 4)&0xF;
        /* Allow zero variance only on exact baseline-length constraints (type 3). */
        bad_num=!isfinite(v[i])||!isfinite(R[i+i*nv])||R[i+i*nv]<0.0||
                (R[i+i*nv]==0.0&&type!=3);
        if (!bad_num&&((R[i+i*nv]==0.0&&fabs(v[i])<=1e-3)||
            (R[i+i*nv]>0.0&&v[i]*v[i]<=fact*R[i+i*nv]))) continue;
        if (bad_num||strict) stat=0;
        sat1=(vflg[i]>>16)&0xFF;
        sat2=(vflg[i]>> 8)&0xFF;
        freq=vflg[i]&0xF;
        stype=type==0?"L":(type==1?"P":"C");
        errmsg(rtk,"large residual (sat=%2d-%2d %s%d v=%6.3f sig=%.3f)\n",
              sat1,sat2,stype,freq+1,v[i],SQRT(R[i+i*nv]));
    }
    return stat;
}
/* relpos()relative positioning ------------------------------------------------------
 *  args:  rtk      IO      gps solution structure
           obs      I       satellite observations
           nu       I       # of user observations (rover)
           nr       I       # of ref observations  (base)
           nav      I       satellite navigation data
 */
static int relpos(rtk_t *rtk, const obsd_t *obs, int nu, int nr,
                  const nav_t *nav)
{
    prcopt_t *opt=&rtk->opt;
    gtime_t time=obs[0].time;
    double *rs,*dts,*var,*y,*e,*azel,*freq,*v,*H,*R,*xp,*Pp,*xa,*bias,dt;
    int i,j,f,n=nu+nr,ns,ny,nv,sat[MAXSAT],iu[MAXSAT],ir[MAXSAT];
    int info,vflg[MAXOBS*NFREQ*2+1],svh[MAXOBS*2];
    int stat=rtk->opt.mode<=PMODE_DGPS?SOLQ_DGPS:SOLQ_FLOAT;
    int nf=opt->ionoopt==IONOOPT_IFLC?1:opt->nf;

    trace(3,"relpos  : nu=%d nr=%d\n",nu,nr);

    /* define local matrices, n=total observations, base + rover */
    rs=mat(6,n);            /* range to satellites */
    dts=mat(2,n);           /* satellite clock biases */
    var=mat(1,n);
    y=mat(nf*2,n);
    e=mat(3,n);
    azel=zeros(2,n);        /* [az, el] */
    freq=zeros(nf,n);

    /* init satellite status arrays */
    for (i=0;i<MAXSAT;i++) {
        rtk->ssat[i].sys=satsys(i+1,NULL); /* gnss system */
        for (j=0;j<NFREQ;j++) {
            rtk->ssat[i].vsat[j]=0;  /* valid satellite */
                rtk->ssat[i].snr_rover[j]=0;
                rtk->ssat[i].snr_base[j] =0;
        }
    }
    /* compute satellite positions, velocities and clocks for base and rover */
    satposs(time,obs,n,nav,opt->sateph,rs,dts,var,svh);

    mw3_prepare_if125(rtk,obs,nu,nr,nav);

    /* calculate [range - measured pseudorange] for base station (phase and code)
         output is in y[nu:nu+nr], see call for rover below for more details                                                 */
    double el_base[MAXSAT];
    for (i=0;i<MAXSAT;i++) el_base[i]=-99.0;
    trace(3,"base station:\n");
    if (!zdres(1,obs+nu,nr,rs+nu*6,dts+nu*2,var+nu,svh+nu,nav,rtk->rb,opt,
               y+nu*nf*2,e+nu*3,azel+nu*2,freq+nu*nf)) {
        errmsg(rtk,"initial base station position error\n");

        free(rs); free(dts); free(var); free(y); free(e); free(azel); free(freq);
        return 0;
    }
    for (i=0;i<nr;i++) {
        if (obs[nu+i].sat>=1&&obs[nu+i].sat<=MAXSAT&&azel[1+(nu+i)*2]!=0.0)
            el_base[obs[nu+i].sat-1]=azel[1+(nu+i)*2];
    }
    /* time diff between base and rover observations */
    if (opt->intpref) {
         /* time-interpolation of base residuals */
        dt=intpres(time,obs+nu,nr,nav,rtk,y+nu*nf*2);
    } else dt=timediff(time,obs[nu].time);
    trace(3,"relpos  : dt=%.3f\n",dt);

     if (opt->mode!=PMODE_MOVEB) {
        /* check if exceeded max age of differential */
        rtk->sol.age=(float)dt;
        if (fabs(rtk->sol.age)>opt->maxtdiff) {
            errmsg(rtk,"age of differential error (age=%.1f)\n",rtk->sol.age);
            free(rs); free(dts); free(var); free(y); free(e); free(azel); free(freq);
            return 1;
        }
    }
    /* select common satellites between rover and base-station */
    if ((ns=selsat(obs,azel,nu,nr,opt,sat,iu,ir))<=0) {
        errmsg(rtk,"no common satellite\n");

        free(rs); free(dts); free(var); free(y); free(e); free(azel); free(freq);
        return 0;
    }
    /* update kalman filter states (pos,vel,acc,ionosp, troposp, sat phase biases) */
    trace(4,"before udstate: x="); tracemat(4,rtk->x,1,NR(opt),13,4);
    udstate(rtk,obs,sat,iu,ir,ns,nav,el_base);
    trace(4,"after udstate x="); tracemat(4,rtk->x,1,NR(opt),13,4);

    for (i=0;i<ns;i++) for (j=0;j<nf;j++) {

        /* snr of base and rover receiver */
        rtk->ssat[sat[i]-1].snr_rover[j]=obs[iu[i]].SNR[j];
        rtk->ssat[sat[i]-1].snr_base[j] =obs[ir[i]].SNR[j];
    }

    /* initialize Pp,xa to zero, xp to rtk->x */
    xp=mat(rtk->nx,1); Pp=zeros(rtk->nx,rtk->nx); xa=mat(rtk->nx,1);
    matcpy(xp,rtk->x,rtk->nx,1);
    matcpy(Pp,rtk->P,rtk->nx,rtk->nx);

    ny=ns*nf*2+2;
    v=mat(ny,1); H=zeros(rtk->nx,ny); R=mat(ny,ny); bias=mat(rtk->nx,1);

    trace(3,"rover:  dt=%.3f\n",dt);
    for (i=0;i<opt->niter;i++) {
        /* calculate zero diff residuals [range - measured pseudorange] for rover (phase and code)
            output is in y[0:nu-1], only shared input with base is nav
                obs  = sat observations
                nu   = # of sats
                rs   = range to sats
                dts  = sat clock biases (rover)
                svh  = sat health flags
                nav  = sat nav data
                xp   = kalman states
                opt  = options
                y    = zero diff residuals (code and phase)
                e    = line of sight unit vectors to sats
                azel = [az, el] to sats                                   */
        if (!zdres(0,obs,nu,rs,dts,var,svh,nav,xp,opt,y,e,azel,freq)) {
            errmsg(rtk,"rover initial position error\n");
            stat=SOLQ_NONE;
            break;
        }
        /* calculate double-differenced residuals and create state matrix from sat angles
                O rtk->ssat[i].resp[j] = residual pseudorange error
                O rtk->ssat[i].resc[j] = residual carrier phase error
                I dt = time diff between base and rover observations
                I Pp = covariance matrix of float solution
                I sat = list of common sats
                I iu,ir = user and ref indices to sats
                I ns = # of sats
                O v = double diff residuals (phase and code)
                O H = partial derivatives
                O R = double diff measurement error covariances
                O vflg = list of sats used for dd  */
        if ((nv=ddres(rtk,nav,obs,dt,xp,Pp,sat,y,e,azel,freq,iu,ir,ns,v,H,R,vflg))<4) {
            errmsg(rtk,"not enough double-differenced residual, n=%d\n", nv);
            stat=SOLQ_NONE;
            break;
        }
        /* kalman filter measurement update, updates x,y,z,sat phase biases, etc
                K=P*H*(H'*P*H+R)^-1
                xp=x+K*v
                Pp=(I-K*H')*P                  */
        trace(3,"before filter x=");tracemat(3,rtk->x,1,NP(opt),13,6);
        if ((info=filter(xp,Pp,H,v,R,rtk->nx,nv))) {
            errmsg(rtk,"filter error (info=%d)\n",info);
            stat=SOLQ_NONE;
            break;
        }
        trace(3,"after filter x=");tracemat(3,xp,1,NP(opt),13,6);
        trace(4,"x(%d)=",i+1); tracemat(4,xp,1,NR(opt),13,4);
    }
    /* calc zero diff residuals again after kalman filter update */
    if (stat!=SOLQ_NONE&&zdres(0,obs,nu,rs,dts,var,svh,nav,xp,opt,y,e,azel,freq)) {

        /* calc double diff residuals again after kalman filter update for float solution */
        nv=ddres(rtk,nav,obs,dt,xp,Pp,sat,y,e,azel,freq,iu,ir,ns,v,NULL,R,vflg);
        
        /* validation of float solution: reject empty/non-finite updates, warn on large finite residuals */
        if (valpos(rtk,v,R,vflg,nv,4.0,0)) {

            /* copy states */
            matcpy(rtk->x,xp,rtk->nx,1);
            matcpy(rtk->P,Pp,rtk->nx,rtk->nx);

            /* update valid satellite status for ambiguity control */
            rtk->sol.ns=0;
            for (i=0;i<ns;i++) for (f=0;f<nf;f++) {
                if (!rtk->ssat[sat[i]-1].vsat[f]) continue;
                rtk->ssat[sat[i]-1].outc[f]=0;
                if (f==0) rtk->sol.ns++; /* valid satellite count by L1 */
            }
            /* too few valid phases */
            if (rtk->sol.ns<4) {
                int valid_code[MAXSAT]={0};
                stat=SOLQ_DGPS;
                /* Count satellites in accepted code DDs, not AR phase flags.
                 * vflg: bits 16-23 = reference satellite, bits 8-15 = other satellite,
                 * bits 4-7 = measurement type, bits 0-3 = zero-based frequency index.
                 * Mark both satellites to count each only once across all DDs. */
                for (i=0;i<nv;i++) {
                    if ((vflg[i]&0xFF)!=0x10) continue; /* type 1: code, frequency index 0 */
                    valid_code[((vflg[i]>>16)&0xFF)-1]=1;
                    valid_code[((vflg[i]>>8)&0xFF)-1]=1;
                }
                rtk->sol.ns=0;
                for (i=0;i<MAXSAT;i++) rtk->sol.ns+=valid_code[i];
            }
        }
        else stat=SOLQ_NONE;
    }
    /* resolve integer ambiguity by LAMBDA */
    if (stat==SOLQ_FLOAT) {
        /* if valid fixed solution, process it */
        if (manage_amb_LAMBDA(rtk,bias,xa,sat,nf,ns,el_base)>1) {

            /* find zero-diff residuals for fixed solution */
            if (zdres(0,obs,nu,rs,dts,var,svh,nav,xa,opt,y,e,azel,freq)) {
                int rejc_bak[MAXSAT][NFREQ],fix_ok=1,n_lk=0;
                for (i=0;i<MAXSAT;i++) for (f=0;f<nf;f++) rejc_bak[i][f]=rtk->ssat[i].rejc[f];

                /* post-fit residuals for fixed solution (xa includes fixed phase biases, rtk->xa does not) */
                nv=ddres(rtk,nav,obs,dt,xa,Pp,sat,y,e,azel,freq,iu,ir,ns,v,NULL,R,vflg);

                /* ensure no locked phase observation was dropped or outlier-rejected by ddres() */
                for (i=0;i<MAXSAT;i++) for (f=0;f<nf;f++) {
                    if (rtk->ssat[i].fix[f]!=2) continue;
                    n_lk++;
                    if (!rtk->ssat[i].vsat[f]||rtk->ssat[i].rejc[f]>rejc_bak[i][f]) {
                        errmsg(rtk,"locked sat rejected in fixed check (sat=%2d F=%d)\n",i+1,f+1);
                        fix_ok=0;
                    }
                }

                /* validation of fixed solution by post-fit residuals */
                if (fix_ok&&n_lk>0&&valpos(rtk,v,R,vflg,nv,4.0,1)) {

                    /* hold integer ambiguity if meet minfix count */
                    if (++rtk->nfix>=rtk->opt.minfix) {
                        // Note that the modear needs to be fix-and-hold in
                        // order for glomodear fix-and-hold to be applied here,
                        // to prevent glomodear alone forcing fix-and-hold.
                        if (rtk->opt.modear==ARMODE_FIXHOLD)
                            holdamb(rtk,xa,el_base);
                        /* switch to kinematic after qualify for hold if in static-start mode */
                        if (rtk->opt.mode==PMODE_STATIC_START) {
                            rtk->opt.mode=PMODE_KINEMA;
                            trace(3,"Fix and hold complete: switch to kinematic mode\n");
                        }
                    }
                    stat=SOLQ_FIX;
                }
            }
        }
    }

    /* save solution status (fixed or float) */
    if (stat==SOLQ_FIX) {
        for (i=0;i<3;i++) {
            rtk->sol.rr[i]=rtk->xa[i];
            rtk->sol.qr[i]=(float)rtk->Pa[i+i*rtk->na];
        }
        rtk->sol.qr[3]=(float)rtk->Pa[1];
        rtk->sol.qr[4]=(float)rtk->Pa[1+2*rtk->na];
        rtk->sol.qr[5]=(float)rtk->Pa[2];

        if (rtk->opt.dynamics) { /* velocity and covariance */
            for (i=3;i<6;i++) {
                rtk->sol.rr[i]=rtk->xa[i];
                rtk->sol.qv[i-3]=(float)rtk->Pa[i+i*rtk->na];
    }
            rtk->sol.qv[3]=(float)rtk->Pa[4+3*rtk->na];
            rtk->sol.qv[4]=(float)rtk->Pa[5+4*rtk->na];
            rtk->sol.qv[5]=(float)rtk->Pa[5+3*rtk->na];
        }
    }
    else if (stat!=SOLQ_NONE) {  /* float or DGPS solution */
        for (i=0;i<3;i++) {
            rtk->sol.rr[i]=rtk->x[i];
            rtk->sol.qr[i]=(float)rtk->P[i+i*rtk->nx];
        }
        rtk->sol.qr[3]=(float)rtk->P[1];
        rtk->sol.qr[4]=(float)rtk->P[1+2*rtk->nx];
        rtk->sol.qr[5]=(float)rtk->P[2];

        if (rtk->opt.dynamics) { /* velocity and covariance */
            for (i=3;i<6;i++) {
                rtk->sol.rr[i]=rtk->x[i];
                rtk->sol.qv[i-3]=(float)rtk->P[i+i*rtk->nx];
            }
            rtk->sol.qv[3]=(float)rtk->P[4+3*rtk->nx];
            rtk->sol.qv[4]=(float)rtk->P[5+4*rtk->nx];
            rtk->sol.qv[5]=(float)rtk->P[5+3*rtk->nx];
        }
    }
    if (stat!=SOLQ_FIX) rtk->nfix=0;
    trace(3,"sol_rr= ");tracemat(3,rtk->sol.rr,1,6,15,3);
    /* save phase measurements */
    for (i=0;i<n;i++) for (j=0;j<opt->nf&&j<NFREQ;j++) {
        if (obs[i].L[j]==0.0) continue;
        rtk->ssat[obs[i].sat-1].pt[obs[i].rcv-1][j]=obs[i].time;
        rtk->ssat[obs[i].sat-1].ph[obs[i].rcv-1][j]=obs[i].L[j];
    }
    for (i=0;i<MAXSAT;i++) for (j=0;j<nf;j++) {
        /* Don't lose track of which sats were used to try and resolve the ambiguities */
        /* if (rtk->ssat[i].fix[j]==2&&stat!=SOLQ_FIX) rtk->ssat[i].fix[j]=1; */
        if (rtk->ssat[i].slip[j]&LLI_SLIP) rtk->ssat[i].slipc[j]++;
        /* Inc lock count if this sat used for good fix */
        if (!rtk->ssat[i].vsat[j]) continue;
        if (rtk->ssat[i].lock[j]<0||(rtk->nfix>0&&rtk->ssat[i].fix[j]>=2))
            rtk->ssat[i].lock[j]++;
    }
    free(rs); free(dts); free(var); free(y); free(e); free(azel); free(freq);
    free(xp); free(Pp);  free(xa);  free(v); free(H); free(R); free(bias);

    if (stat!=SOLQ_NONE) rtk->sol.stat=stat;

    return stat!=SOLQ_NONE;
}
/* initialize RTK control ------------------------------------------------------
* initialize RTK control struct
* args   : rtk_t    *rtk    IO  TKk control/result struct
*          prcopt_t *opt    I   positioning options (see rtklib.h)
* return : none
*-----------------------------------------------------------------------------*/
extern void rtkinit(rtk_t *rtk, const prcopt_t *opt)
{
    sol_t sol0={{0}};
    ambc_t ambc0={{{0}}};
    ssat_t ssat0={0};
    int i;

    trace(3,"rtkinit :\n");

    rtk->sol=sol0;
    for (i=0;i<6;i++) rtk->rb[i]=0.0;
    rtk->nx=opt->mode<=PMODE_FIXED?NX(opt):pppnx(opt);
    rtk->na=opt->mode<=PMODE_FIXED?NR(opt):pppnx(opt);
    rtk->tt=0.0;
    rtk->epoch=0;
    rtk->x=zeros(rtk->nx,1);
    rtk->P=zeros(rtk->nx,rtk->nx);
    rtk->xa=zeros(rtk->na,1);
    rtk->Pa=zeros(rtk->na,rtk->na);
    rtk->nfix=rtk->neb=0;
    for (i=0;i<MAXSAT;i++) {
        rtk->ambc[i]=ambc0;
        rtk->ssat[i]=ssat0;
    }
    rtk->holdamb=0;
    rtk->excsat=0;
    rtk->nb_ar=0;
    for (i=0;i<MAXERRMSG;i++) rtk->errbuf[i]=0;
    rtk->opt=*opt;
    rtk->initial_mode=rtk->opt.mode;
    rtk->sol.thres=(float)opt->thresar[0];
    rtk->intpres_nb=0;
    if (g_lo_confirm.rtk==rtk) memset(&g_lo_confirm,0,sizeof(g_lo_confirm));
}
/* free rtk control ------------------------------------------------------------
* free memory for rtk control struct
* args   : rtk_t    *rtk    IO  rtk control/result struct
* return : none
*-----------------------------------------------------------------------------*/
extern void rtkfree(rtk_t *rtk)
{
    trace(3,"rtkfree :\n");

    rtk->nx=rtk->na=0;
    free(rtk->x ); rtk->x =NULL;
    free(rtk->P ); rtk->P =NULL;
    free(rtk->xa); rtk->xa=NULL;
    free(rtk->Pa); rtk->Pa=NULL;
}
/* precise positioning ---------------------------------------------------------
* input observation data and navigation message, compute rover position by
* precise positioning
* args   : rtk_t *rtk       IO  RTK control/result struct
*            rtk->sol       IO  solution
*                .time      O   solution time
*                .rr[]      IO  rover position/velocity
*                               (I:fixed mode,O:single mode)
*                .dtr[0]    O   receiver clock bias (s)
*                .dtr[1-5]  O   receiver GLO/GAL/BDS/IRN/QZS-GPS time offset (s)
*                .Qr[]      O   rover position covariance
*                .stat      O   solution status (SOLQ_???)
*                .ns        O   number of valid satellites
*                .age       O   age of differential (s)
*                .ratio     O   ratio factor for ambiguity validation
*            rtk->rb[]      IO  base station position/velocity
*                               (I:relative mode,O:moving-base mode)
*            rtk->nx        I   number of all states
*            rtk->na        I   number of integer states
*            rtk->ns        O   number of valid satellites in use
*            rtk->tt        O   time difference between current and previous (s)
*            rtk->x[]       IO  float states pre-filter and post-filter
*            rtk->P[]       IO  float covariance pre-filter and post-filter
*            rtk->xa[]      O   fixed states after AR
*            rtk->Pa[]      O   fixed covariance after AR
*            rtk->ssat[s]   IO  satellite {s+1} status
*                .sys       O   system (SYS_???)
*                .az   [r]  O   azimuth angle   (rad) (r=0:rover,1:base)
*                .el   [r]  O   elevation angle (rad) (r=0:rover,1:base)
*                .vs   [r]  O   data valid single     (r=0:rover,1:base)
*                .resp [f]  O   freq(f+1) pseudorange residual (m)
*                .resc [f]  O   freq(f+1) carrier-phase residual (m)
*                .vsat [f]  O   freq(f+1) data valid (0:invalid,1:valid)
*                .fix  [f]  O   freq(f+1) ambiguity flag
*                               (0:nodata,1:float,2:fix,3:hold)
*                .slip [f]  O   freq(f+1) cycle slip flag
*                               (bit8-7:rcv1 LLI, bit6-5:rcv2 LLI,
*                                bit2:parity unknown, bit1:slip)
*                .lock [f]  IO  freq(f+1) carrier lock count
*                .outc [f]  IO  freq(f+1) carrier outage count
*                .slipc[f]  IO  freq(f+1) cycle slip count
*                .rejc [f]  IO  freq(f+1) data reject count
*                .gf        IO  geometry-free phase (L1-L2 or L1-L5) (m)
*            rtk->nfix      IO  number of continuous fixes of ambiguity
*            rtk->neb       IO  bytes of error message buffer
*            rtk->errbuf    IO  error message buffer
*            rtk->tstr      O   time string for debug
*            rtk->opt       I   processing options
*          obsd_t *obs      I   observation data for an epoch
*                               obs[i].rcv=1:rover,2:reference
*                               sorted by receiver and satellte
*          int    n         I   number of observation data
*          nav_t  *nav      I   navigation messages
* return : status (0:no solution,1:valid solution)
* notes  : before calling function, base station position rtk->sol.rb[] should
*          be properly set for relative mode except for moving-baseline
*-----------------------------------------------------------------------------*/
extern int rtkpos(rtk_t *rtk, const obsd_t *obs, int n, const nav_t *nav)
{
    prcopt_t *opt=&rtk->opt;
    sol_t solb={{0}};
    gtime_t time;
    int i,nu,nr;
    char msg[128]="";

    char tstr[40];
    trace(3,"rtkpos  : time=%s n=%d\n",time2str(obs[0].time,tstr,3),n);
    trace(4,"obs=\n"); traceobs(4,obs,n);
    /*trace(5,"nav=\n"); tracenav(5,nav);*/

    /* set base station position */
    if (opt->refpos<=POSOPT_RINEX&&opt->mode!=PMODE_SINGLE&&
        opt->mode!=PMODE_MOVEB) {
        for (i=0;i<6;i++) rtk->rb[i]=i<3?opt->rb[i]:0.0;
    }

    /* count rover/base station observations */
    for (nu=0;nu   <n&&obs[nu   ].rcv==1;nu++) ;
    for (nr=0;nu+nr<n&&obs[nu+nr].rcv==2;nr++) ;

    time=rtk->sol.time; /* previous epoch */

    /* rover position and time by single point positioning, skip if
     position variance smaller than threshold */
    if (rtk->P[0]==0||rtk->P[0]>STD_PREC_VAR_THRESH) {
        if (!pntpos(obs,nu,nav,&rtk->opt,&rtk->sol,NULL,rtk->ssat,msg)) {
            errmsg(rtk,"point pos error (%s)\n",msg);

            if (!rtk->opt.dynamics) {
                outsolstat(rtk,nav);
                return 0;
            }
        }
    } else rtk->sol.time=obs[0].time;
    if (time.time!=0) rtk->tt=timediff(rtk->sol.time,time);

    /* return to static start if long delay without rover data */
    if (fabs(rtk->tt)>300&&rtk->initial_mode==PMODE_STATIC_START) {
        rtk->opt.mode=PMODE_STATIC_START;
        for (i=0;i<3;i++) initx(rtk,rtk->sol.rr[i],VAR_POS,i);
        if (rtk->opt.dynamics) {
            for (i=3;i<6;i++) initx(rtk,1E-6,VAR_VEL,i);
            for (i=6;i<9;i++) initx(rtk,1E-6,VAR_ACC,i);
        }
        trace(3,"No data for > 5 min: switch back to static mode:\n");
    }

    /* single point positioning */
    if (opt->mode==PMODE_SINGLE) {
        outsolstat(rtk,nav);
        return 1;
    }
    /* suppress output of single solution */
    if (!opt->outsingle) {
        rtk->sol.stat=SOLQ_NONE;
    }
    /* precise point positioning */
    if (opt->mode>=PMODE_PPP_KINEMA) {
        pppos(rtk,obs,nu,nav);
        outsolstat(rtk,nav);
        return 1;
    }
    /* check number of data of base station */
    if (nr==0) {
        errmsg(rtk,"no base station observation data for rtk\n");
        outsolstat(rtk,nav);
        return 1;
    }
    if (opt->mode==PMODE_MOVEB) { /*  moving baseline */
        /* estimate position/velocity of base station,
           skip if position variance below threshold*/
        if (rtk->P[0]==0||rtk->P[0]>STD_PREC_VAR_THRESH) {
            if (!pntpos(obs+nu,nr,nav,&rtk->opt,&solb,NULL,NULL,msg)) {
                errmsg(rtk,"base station position error (%s)\n",msg);
                return 0;
            }
            /* if base position uninitialized, use full position */
            if (fabs(rtk->rb[0])<0.1)
                for (i=0;i<3;i++) rtk->rb[i]=solb.rr[i];
            /* else filter base position to reduce noise from single precision solution */
            else
                for (i=0;i<3;i++) {
                    rtk->rb[i]=0.95*rtk->rb[i]+0.05*solb.rr[i];
                    rtk->rb[i+3]=0; /* set velocity to zero */
                }
        } else solb.time=obs[nu].time;
        trace(3,"basex= %.3f %.3f\n",rtk->rb[0],solb.rr[0]);

        rtk->sol.age=(float)timediff(rtk->sol.time,solb.time);

        if (fabs(rtk->sol.age)>MIN(TTOL_MOVEB,opt->maxtdiff)) {
            errmsg(rtk,"time sync error for moving-base (age=%.1f)\n",rtk->sol.age);
            return 0;
        }

        /* time-synchronized position of base station */
        /* single position velocity solution too noisy to be helpful */
        /*for (i=0;i<3;i++) rtk->rb[i]+=rtk->rb[i+3]*rtk->sol.age; */

    trace(3,"base pos: "); tracemat(3,rtk->rb,1,3,13,4);
    }

    /* Relative positioning */
    relpos(rtk,obs,nu,nr,nav);
    rtk->epoch++;
    outsolstat(rtk,nav);

    return 1;
}
