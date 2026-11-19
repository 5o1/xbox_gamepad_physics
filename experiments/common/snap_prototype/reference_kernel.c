/* Classical RK4 between located, perfectly inelastic stop/probe events.
 * Memory/relay updates use only accepted step-start states. No RK stage commits.
 * No engine code is linked or modified. Output: q,v,z,P_meas,limit_impulse.
 */
#include <math.h>
#include <stddef.h>

typedef struct {double mass,c,Fp,T; int continuous;} Model;
static double force(Model *b,int z,double q) {
  double u=q/b->T;
  if (!b->continuous) return b->Fp*(z ? .5+(.15/.35)*(u-.65) : .3+(.7/.45)*u);
  double a=z?.15:.45, end=z?.3:.65;
  if(u<=a)return b->Fp*(.3+(.7/.45)*u);
  if(u>=end)return b->Fp*(.5+(.15/.35)*(u-.65));
  double x=M_PI*(u-a)/(end-a);
  return b->Fp*(z ? .35+((.3+(.7/.45)*.15)-.35)*(1+cos(x))/2 : .75+.25*cos(x));
}
static void rk(Model *b,int z,double P,double q,double v,double h,double *Q,double *V) {
 double a1=(P-force(b,z,q)-b->c*v)/b->mass;
 double v2=v+h*a1/2,q2=q+h*v/2,a2=(P-force(b,z,q2)-b->c*v2)/b->mass;
 double v3=v+h*a2/2,q3=q+h*v2/2,a3=(P-force(b,z,q3)-b->c*v3)/b->mass;
 double v4=v+h*a3,q4=q+h*v3,a4=(P-force(b,z,q4)-b->c*v4)/b->mass;
 *Q=q+h*(v+2*v2+2*v3+v4)/6;
 *V=v+h*(a1+2*a2+2*a3+a4)/6;
}
void simulate(long n,double h,double mass,double c,double Fp,double T,int continuous,
              const double *P,const double *S,int probe,double *out) {
 Model b={mass,c,Fp,T,continuous}; double q=0,v=0; int z=0;
 for(long i=0;i<n;i++) {
   if(z==0 && q>=(continuous?.65:.45)*T)z=1;
   else if(z==1 && q<=(continuous?.15:.30)*T)z=0;
   double s0=probe?S[i]:-T, sv=probe?(S[i+1]-s0)/h:0;
   double remain=h,elapsed=0,limImpulse=0,contactImpulse=0;
   // Enforce a velocity jump of the unilateral moving constraint at a corner.
   if(probe && s0>=0 && q<=s0+T*1e-12 && v<sv) {
     contactImpulse+=mass*(sv-v);q=s0;v=sv;
   }
   for(int ev=0;ev<8 && remain>h*1e-13;ev++) {
     double s=s0+sv*elapsed;
     // If the cap is held at the top stop, wait for the moving probe to
     // arrive instead of repeatedly locating the same zero-time stop event.
     if(q==0 && v==0 && P[i]-force(&b,z,q)<=0 && probe && s<0 && s0+sv*h>0) {
       double wait=-s/sv;elapsed+=wait;remain-=wait;s=0;
     }
     if(probe && s>=-T*1e-12 && fabs(q-s)<T*1e-11 && v<sv) {
       contactImpulse+=mass*(sv-v);q=fmax(0,s);v=sv;
     }
     double lambda=force(&b,z,q)+c*sv-P[i];
     if(probe && s>=0 && fabs(q-s)<T*1e-11 && fabs(v-sv)<T/h*1e-10 && lambda>=0) {
       double qend=s0+sv*h;
       if(qend>=0 && qend<=T) {
         // lambda is integrated by Simpson's rule; q constrained, acceleration=0.
         double mid=(q+qend)/2;
         contactImpulse+=remain*((force(&b,z,q)+4*force(&b,z,mid)+force(&b,z,qend))/6+c*sv-P[i]);
         q=qend;v=sv;
         if(qend==T && sv>0){limImpulse+=mass*sv;v=0;}
         remain=0;break;
       }
     }
     double net=P[i]-force(&b,z,q)-c*v;
     if(q==0 && v<=0 && net<=0 && (!probe || s0+sv*h<=0)) {q=0;v=0;remain=0;break;}
     if(q==T && v>=0 && net>=0) {q=T;v=0;remain=0;break;}
     double Q,V;rk(&b,z,P[i],q,v,remain,&Q,&V);
     int event=0;double earliest=remain;
     // Locate first endpoint crossing by bisection, rerunning RK4 from accepted state.
     for(int kind=1;kind<=3;kind++) {
       if(kind==3 && !probe)continue;
       double bound=kind==1?0:kind==2?T:s0+sv*(elapsed+remain);
       int crossed=kind==1?Q<0:kind==2?Q>T:(bound>=0 && Q<bound);
       if(!crossed)continue;
       double lo=0,hi=remain;
       for(int it=0;it<42;it++) {
         double mid=(lo+hi)/2,x,w;rk(&b,z,P[i],q,v,mid,&x,&w);
         double B=kind==1?0:kind==2?T:s0+sv*(elapsed+mid);
         int beyond=kind==2?x>B:x<B;
         if(beyond)hi=mid;else lo=mid;
       }
       if(hi<earliest || event==0){earliest=hi;event=kind;}
     }
     if(!event){q=Q;v=V;remain=0;break;}
     rk(&b,z,P[i],q,v,earliest,&Q,&V);
     elapsed+=earliest;remain-=earliest;
     if(event==3){q=s0+sv*elapsed;contactImpulse+=mass*fmax(0,sv-V);v=sv;}
     else {q=event==1?0:T;limImpulse+=mass*fabs(V);v=0;}
   }
   double *r=out+5*i;r[0]=q;r[1]=v;r[2]=z;r[3]=probe?contactImpulse/h:P[i];r[4]=limImpulse;
 }
}
