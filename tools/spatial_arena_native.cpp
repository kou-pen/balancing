// Host-only acceleration of spatial_balance.py; no board I/O or firmware linkage.
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <algorithm>
#include <stdexcept>
using namespace Eigen;
using V=Matrix<double,12,1>;using M=Matrix<double,12,12>;
using J=Matrix<double,3,12>;using A=Matrix<double,4,12>;
using S=Matrix<double,24,1>;using U=Matrix<double,6,1>;
constexpr double pi=3.14159265358979323846,dt=.002,g=9.80665;
constexpr int ROLL=3,PITCH=4,YAW=5,AL=6,LL=8,WL=10;
struct Params {double radius,track,body_height,body_roll,body_pitch,body_yaw,wheel_spin,wheel_trans,damping,mu;double mass[19],inertia[6],basis[36];double tire_mode,mu_dynamic;};
struct Kin {std::array<Vector3d,19> p;std::array<J,19> jp,jw;std::array<Matrix3d,19>I;A contact;Matrix<double,2,12> lateral;Vector2d gap;};
struct Fail{int code;};
Vector3d height(double x,double y){
 const double zones[5][6]={{1.65,0,1.2,.85,.11,0},{0,1.65,.85,1.2,.11,0},{-1.65,0,1.1,.85,.012,1},{0,-1.65,1,1.1,.07,2},{2,2,.8,.8,.045,0}};
 Vector3d result=Vector3d::Zero();
 for(auto& z:zones){
  double u=(x-z[0])/z[2],v=(y-z[1])/z[3];
  if(std::abs(u)>=1||std::abs(v)>=1)continue;
  double a=1-u*u,b=1-v*v,da=-6*u*a*a/z[2],db=-6*v*b*b/z[3];a=a*a*a;b=b*b*b;
  double f=1,fx=0,fy=0;
  if(z[5]==1){double k=2*pi/.55,l=2*pi/.74;f=std::sin(k*x)*std::cos(l*y+.45);fx=k*std::cos(k*x)*std::cos(l*y+.45);fy=-l*std::sin(k*x)*std::sin(l*y+.45);}
  if(z[5]==2){f=u;fx=1/z[2];}
  result+=z[4]*Vector3d(a*b*f,b*(da*f+a*fx),a*(db*f+b*fy));
 }
 return result;
}
Kin kin(const Params& p,const V& q){
 if(!q.allFinite()||q[8]<.2||q[8]>.4||q[9]<.2||q[9]>.4||std::abs(q[3])>1.2||std::abs(q[4])>1.2)throw Fail{1};
 for(int i=0;i<2;i++)if(std::abs(q[AL+i])+std::acos(q[LL+i]/.44)>pi)throw Fail{1};
 Kin k;const Vector3d up=Vector3d::UnitZ();
 const Matrix3d Rz=AngleAxisd(q[YAW],up).toRotationMatrix(),Rp=Rz*AngleAxisd(q[PITCH],Vector3d::UnitY()).toRotationMatrix(),R=Rp*AngleAxisd(q[ROLL],Vector3d::UnitX()).toRotationMatrix();
 const Vector3d axle=R.col(1);Matrix3d E;E.col(0)=Rp.col(0);E.col(1)=Rz.col(1);E.col(2)=up;
 for(int i=0;i<19;i++){k.jp[i].setZero();k.jw[i].setZero();k.I[i].setZero();k.jp[i].leftCols<3>().setIdentity();k.jw[i].middleCols<3>(ROLL)=E;}
 k.p[0]=q.head<3>()+R*Vector3d(0,0,p.body_height);
 k.I[0]=R*Vector3d(p.body_roll,p.body_pitch,p.body_yaw).asDiagonal()*R.transpose();
 for(int side=0;side<2;side++){
  int ia=AL+side,il=LL+side,iw=WL+side;
  double c=q[il]/.44,z=std::sqrt(1-c*c);
  Matrix3d leg=R*AngleAxisd(-q[ia],Vector3d::UnitY()).toRotationMatrix();
  Vector3d off=R*Vector3d(0,(.5-side)*p.track,0);
  for(int j=0;j<9;j++){
   int i=1+9*side+j;double x=p.basis[2*j],y=p.basis[2*j+1],xs=p.basis[18+2*j],ys=p.basis[19+2*j];
   Vector3d arm=leg*Vector3d(c*x+z*xs,0,c*y+z*ys);
   k.p[i]=q.head<3>()+off+arm;
   k.jp[i].col(ia)=-axle.cross(arm);
   k.jp[i].col(il)=leg*Vector3d((x-c/z*xs)/.44,0,(y-c/z*ys)/.44);
   if(j<6){k.jw[i].col(ia)=-axle;k.jw[i].col(il)=(j%2==0?1.:-1.)*axle/(.44*z);k.I[i]=p.inertia[j]*axle*axle.transpose();}
   if(j==8){k.jw[i].col(ia)=-axle;k.jw[i].col(il)=-axle/(.44*z);k.jw[i].col(iw)=axle;k.I[i]=p.wheel_trans*Matrix3d::Identity()+(p.wheel_spin-p.wheel_trans)*axle*axle.transpose();}
  }
 }
 for(int i=0;i<19;i++)for(int j=0;j<3;j++)k.jp[i].col(ROLL+j)=E.col(j).cross(k.p[i]-q.head<3>());
 for(int side=0;side<2;side++){
  int i=9+9*side;Vector3d center=k.p[i],radial=-p.radius*(up-axle.z()*axle).normalized(),n;double norm=0.;bool done=false;
  for(int j=0;j<24;j++){Vector3d pt=center+radial,h=height(pt.x(),pt.y());n=Vector3d(-h.y(),-h.z(),1).normalized();Vector3d plane=n-n.dot(axle)*axle;norm=plane.norm();if(norm<.3)throw Fail{2};Vector3d next=-p.radius*plane/norm;if((next-radial).norm()<1e-12){radial=next;done=true;break;}radial=next;}
  if(!done)throw Fail{2};
  Vector3d pt=center+radial,f=axle.cross(n)/norm,l=n.cross(f);
  k.gap[side]=(pt.z()-height(pt.x(),pt.y()).x())*n.z();
  J jc=k.jp[i];for(int j=0;j<12;j++)jc.col(j)+=k.jw[i].col(j).cross(radial);
  k.contact.row(2*side)=n.transpose()*jc;k.contact.row(2*side+1)=f.transpose()*jc;k.lateral.row(side)=l.transpose()*jc;
 }
 return k;
}
// Regularized sticking/sliding model: six contact rows, two normal constraints,
// and two coupled friction disks. Candidate coefficients are not inferred from Shore hardness.
V tire_accel(const Params& p,const Kin& k,const Kin& kp,const Kin& km,const M& mass,const V& rhs_free,const V& v,double h,double* metrics,bool check){
 using J6=Matrix<double,6,12>;using V6=Matrix<double,6,1>;using M6=Matrix<double,6,6>;
 J6 Jc,Jp,Jm;
 for(int i=0;i<2;i++){
  Jc.middleRows<2>(3*i)=k.contact.middleRows<2>(2*i);Jc.row(3*i+2)=k.lateral.row(i);
  Jp.middleRows<2>(3*i)=kp.contact.middleRows<2>(2*i);Jp.row(3*i+2)=kp.lateral.row(i);
  Jm.middleRows<2>(3*i)=km.contact.middleRows<2>(2*i);Jm.row(3*i+2)=km.lateral.row(i);
 }
 V6 speed=Jc*v,desired=-(Jp-Jm)*v/(2*h);
 Vector2d mu;
 for(int i=0;i<2;i++){
  desired[3*i]-=25*speed[3*i]+625*k.gap[i];
  // Relax tangential velocity in 20 ms; small compliance makes redundant rows nonsingular.
  desired.segment<2>(3*i+1)-=speed.segment<2>(3*i+1)/.02;
  double ratio=speed.segment<2>(3*i+1).norm()/.03;
  mu[i]=p.mu_dynamic+(p.mu-p.mu_dynamic)*std::exp(-ratio*ratio);
 }
 LDLT<M> ld(mass);if(ld.info()!=Success||!ld.isPositive())throw Fail{4};
 V a0=ld.solve(rhs_free);Matrix<double,12,6> response=ld.solve(Jc.transpose());
 M6 W=Jc*response;for(int i:{1,2,4,5})W(i,i)+=.015;
 V6 b=desired-Jc*a0;LDLT<M6> solver(W);if(solver.info()!=Success||!solver.isPositive())throw Fail{4};
 V6 lam=solver.solve(b);
 auto inside=[&](){for(int i=0;i<2;i++)if(lam.segment<2>(3*i+1).norm()>mu[i]*std::max(0.,lam[3*i])+1e-7)return false;return true;};
 if(!inside()){
  // Tangential active set: when the unconstrained force exceeds the available
  // grip, release both tangential constraints for that wheel and apply a bounded
  // sliding force. Re-solve normal reactions and the other wheel each iteration.
  std::array<bool,2> sliding{false,false};std::array<Vector2d,2> direction;
  for(int iter=0;iter<16;iter++){
   for(int i=0;i<2;i++)if(!sliding[i]&&lam.segment<2>(3*i+1).norm()>mu[i]*std::max(0.,lam[3*i])+1e-7){
    sliding[i]=true;Vector2d vt=speed.segment<2>(3*i+1);
    direction[i]=vt.norm()>.003?Vector2d(-vt.normalized()):Vector2d(lam.segment<2>(3*i+1).normalized());
   }
   M6 system=W;V6 target=b;
   for(int i=0;i<2;i++)if(sliding[i])for(int j=0;j<2;j++){
    int row=3*i+1+j;system.row(row).setZero();system(row,row)=1.;system(row,3*i)=-mu[i]*direction[i][j];target[row]=0.;
   }
   FullPivLU<M6> solve(system);if(!solve.isInvertible())throw Fail{4};lam=solve.solve(target);
   if(inside())break;
   if(iter==15)throw Fail{4};
  }
 }
 V a=a0+response*lam;if(!a.allFinite()||!lam.allFinite())throw Fail{4};
 for(int i=0;i<2;i++){
  double n=lam[3*i];if(check&&n<=0)throw Fail{3};
  if(metrics){metrics[i]=n;metrics[2+i]=speed[3*i+2];metrics[4+i]=lam.segment<2>(3*i+1).norm()/std::max(n,1e-12);metrics[6+i]=k.gap[i];metrics[8+i]=speed[3*i+1];metrics[10+i]=lam[3*i+1];metrics[12+i]=lam[3*i+2];metrics[14+i]=mu[i];}
 }
 return a;
}
V accel(const Params& p,const S& s,const U& u,const Vector3d& force,double* metrics,bool check){
 V q=s.head<12>(),v=s.tail<12>();Kin k=kin(p,q);
 double h=1e-5/std::max(1.,v.norm());
 Kin kp=kin(p,q+h*v),km=kin(p,q-h*v);
 M mass=M::Zero();V bias=V::Zero(),Q=k.jp[0].transpose()*force;
 for(int i=0;i<19;i++){
  const J& j=k.jp[i];const J& w=k.jw[i];const Matrix3d& I=k.I[i];
  Vector3d omega=w*v;
  mass.noalias()+=p.mass[i]*j.transpose()*j;
  mass.noalias()+=w.transpose()*I*w;
  bias.noalias()+=p.mass[i]*j.transpose()*((kp.jp[i]-km.jp[i])*v/(2*h)+g*Vector3d::UnitZ());
  bias.noalias()+=w.transpose()*(I*((kp.jw[i]-km.jw[i])*v/(2*h))+omega.cross(I*omega));
 }
 for(int i=0;i<2;i++){Q[AL+i]+=u[2*i]+u[2*i+1];Q[LL+i]+=(u[2*i+1]-u[2*i])/(.44*std::sqrt(1-std::pow(q[LL+i]/.44,2)));Q[WL+i]+=u[4+i];}
 if(p.tire_mode>0)return tire_accel(p,k,kp,km,mass,Q-bias,v,h,metrics,check);
 Vector2d slip=k.lateral*v,lf=-p.damping*slip;Q.noalias()+=k.lateral.transpose()*lf;
 Vector4d rhs=-(kp.contact-km.contact)*v/(2*h)-25*k.contact*v;rhs[0]-=625*k.gap[0];rhs[2]-=625*k.gap[1];
 LDLT<M> ld(mass);if(ld.info()!=Success||!ld.isPositive())throw Fail{4};
 V free=ld.solve(Q-bias);Matrix<double,12,4> C=ld.solve(k.contact.transpose());
 Matrix4d schur=k.contact*C;LDLT<Matrix4d> sd(schur);if(sd.info()!=Success||!sd.isPositive())throw Fail{4};
 Vector4d lam=sd.solve(rhs-k.contact*free);
 V a=free+C*lam;
 if(!a.allFinite()||!lam.allFinite())throw Fail{4};
 for(int i=0;i<2;i++){
  double n=lam[2*i],t=std::hypot(lam[2*i+1],lf[i]);
  if(check&&n<=0)throw Fail{3};
  if(check&&t>p.mu*n)throw Fail{5};
  if(metrics){metrics[i]=n;metrics[2+i]=slip[i];metrics[4+i]=t/std::max(n,1e-12);metrics[6+i]=k.gap[i];metrics[8+i]=k.contact.row(2*i+1).dot(v);metrics[10+i]=lam[2*i+1];metrics[12+i]=lf[i];metrics[14+i]=p.mu;}
 }
 return a;
}
extern "C" int arena_height(double x,double y,double* out){Map<Vector3d> dest(out);dest=height(x,y);return 0;}
extern "C" int arena_accel(const Params* p,const double* state,const double* input,const double* force,double* out,double* metrics,int check){
 try{Map<V> dest(out);dest=accel(*p,Map<const S>(state),Map<const U>(input),Map<const Vector3d>(force),metrics,check!=0);return 0;}catch(Fail e){return e.code;}catch(...){return 4;}
}
extern "C" int arena_step(const Params* p,const double* state,const double* input,const double* force,double* out){
 try{
  const S s=Map<const S>(state);const U u=Map<const U>(input);const Vector3d f=Map<const Vector3d>(force);
  auto derivative=[&](const S& x){S y;y.head<12>()=x.tail<12>();y.tail<12>()=accel(*p,x,u,f,nullptr,true);return y;};
  S a=derivative(s),b=derivative(s+dt*a/2),c=derivative(s+dt*b/2),d=derivative(s+dt*c);
  S next=s+dt*(a+2*b+2*c+d)/6;
  // 最終点も幾何条件を検査する。
  kin(*p,next.head<12>());
  Map<S> dest(out);dest=next;return 0;
 }catch(Fail e){return e.code;}catch(...){return 4;}
}
