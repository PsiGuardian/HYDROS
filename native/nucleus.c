// HYDROS NUCLEUS: packed f64 contact/joint iteration. No external imports.
#ifdef SIMD
#include <wasm_simd128.h>
#endif
typedef struct {double x,y,z;} V;
static inline V v(double x,double y,double z){return (V){x,y,z};}
static inline V add(V a,V b){return v(a.x+b.x,a.y+b.y,a.z+b.z);}
static inline V sub(V a,V b){return v(a.x-b.x,a.y-b.y,a.z-b.z);}
static inline V mul(V a,double s){return v(a.x*s,a.y*s,a.z*s);}
static inline double dot(V a,V b){
#ifdef SIMD
 v128_t p=wasm_f64x2_mul(wasm_f64x2_make(a.x,a.y),wasm_f64x2_make(b.x,b.y));return (wasm_f64x2_extract_lane(p,0)+wasm_f64x2_extract_lane(p,1))+a.z*b.z;
#else
 return (a.x*b.x+a.y*b.y)+a.z*b.z;
#endif
}
static inline V cross(V a,V b){return v(a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x);}
static inline double norm(V a){return __builtin_sqrt(dot(a,a));}
static inline double max(double a,double b){return a>b?a:b;}
static inline double min(double a,double b){return a<b?a:b;}
static inline double absd(double x){return __builtin_fabs(x);}
static inline V load(double *a){return v(a[0],a[1],a[2]);}
static inline void store(double *a,V x){a[0]=x.x;a[1]=x.y;a[2]=x.z;}
static inline V get(double *s,int n,int i,int k){return v(s[k*n+i],s[(k+1)*n+i],s[(k+2)*n+i]);}
static inline void set(double *s,int n,int i,int k,V a){s[k*n+i]=a.x;s[(k+1)*n+i]=a.y;s[(k+2)*n+i]=a.z;}
static inline V invI(double *s,int n,int i,V a){return v(dot(get(s,n,i,7),a),dot(get(s,n,i,10),a),dot(get(s,n,i,13),a));}
static inline V omega(double *s,int n,int i){return invI(s,n,i,get(s,n,i,3));}
static inline V relative(double *s,int n,int i,int j,V a,V b){return sub(add(get(s,n,j,0),cross(omega(s,n,j),b)),add(get(s,n,i,0),cross(omega(s,n,i),a)));}
static inline void impulse(double *s,int n,int i,V r,V a){double m=s[6*n+i];if(m==0)return;set(s,n,i,0,add(get(s,n,i,0),mul(a,m)));set(s,n,i,3,add(get(s,n,i,3),cross(r,a)));}
static inline void linear(double *s,int n,int i,int j,V a,V b,V x){impulse(s,n,i,a,mul(x,-1));impulse(s,n,j,b,x);}
static inline void angular(double *s,int n,int i,int j,V x){if(s[6*n+i]!=0)set(s,n,i,3,sub(get(s,n,i,3),x));if(s[6*n+j]!=0)set(s,n,j,3,add(get(s,n,j,3),x));}
static inline V matrix(double *k,V a){return v(dot(load(k),a),dot(load(k+3),a),dot(load(k+6),a));}
static inline double mass(double *k,V a){return dot(a,matrix(k,a));}
static inline V clamp(V a,double cap){double l=norm(a);return l>cap?mul(a,cap/l):a;}
static inline double kinetic(double *s,int n,int i){double im=s[6*n+i];if(im==0)return 0;V u=get(s,n,i,0);return .5*dot(u,u)/im+.5*dot(get(s,n,i,3),omega(s,n,i));}
__attribute__((export_name("grip_abi"))) int grip_abi(void){return 1;}
// row: endpoints, kind, arms, axis, target/mu, caps, limit rates,
// accumulated normal/stop, linear/tangent, angular, two 3x3 response blocks.
static int solve_row(double *s,int n,double *r,double *bias){
  int i=(int)r[0],j=(int)r[1],kind=(int)r[2];V a=load(r+3),b=load(r+6),u=load(r+9);double *K=r+25,*A=r+34;
  V rel=relative(s,n,i,j,a,b),lin=load(r+19),ang=load(r+22);
  if(kind==0){double d=mass(K,u);if(!(d>0))return 1;double next=max(0,r[18]+(r[12]-dot(rel,u))/d);linear(s,n,i,j,a,b,mul(u,next-r[18]));r[18]=next;
   rel=relative(s,n,i,j,a,b);V t=sub(rel,mul(u,dot(rel,u)));double speed=norm(t);V jt=lin;if(speed>1e-14){V q=mul(t,1/speed);d=mass(K,q);if(!(d>0))return 2;jt=sub(jt,mul(q,speed/d));}jt=clamp(jt,r[13]*next);linear(s,n,i,j,a,b,sub(jt,lin));store(r+19,jt);return 0;}
  if(kind==4){double speed=norm(rel);if(speed>1e-14){V q=mul(rel,1/speed);double d=mass(K,q);if(!(d>0))return 4;V next=sub(lin,mul(q,speed/d));if(norm(next)>r[14]){next=clamp(next,r[14]);r[13]=1;}double before=kinetic(s,n,i)+kinetic(s,n,j);linear(s,n,i,j,a,b,sub(next,lin));r[12]+=kinetic(s,n,i)+kinetic(s,n,j)-before;store(r+19,next);}return 0;}
  if(kind==5){V w=sub(omega(s,n,j),omega(s,n,i)),rel=sub(w,mul(u,dot(w,u)));double speed=norm(rel);if(speed>=1e-14){V q=mul(rel,1/speed);double d=mass(A,q);if(d>0){V next=clamp(sub(ang,mul(q,speed/d)),r[15]);angular(s,n,i,j,sub(next,ang));store(r+22,next);}}return 0;}
  if(kind==3)rel=sub(rel,mul(u,dot(rel,u)));if(bias)rel=sub(rel,load(bias));double speed=norm(rel);
  if(speed>1e-14){V q=mul(rel,1/speed);double d=mass(K,q);if(!(d>0))return 3;V next=clamp(sub(lin,mul(q,speed/d)),max(0,r[14]-(kind==3?absd(r[18]):0)));linear(s,n,i,j,a,b,sub(next,lin));lin=next;store(r+19,lin);}
  if(kind==1)return 0;
  V w=sub(omega(s,n,j),omega(s,n,i));if(kind==2)w=sub(w,mul(u,dot(w,u)));if(bias)w=sub(w,load(bias+3));double spin=norm(w);
  if(spin>1e-14){V q=mul(w,1/spin);double d=mass(A,q);if(d>0){V next=clamp(sub(ang,mul(q,spin/d)),max(0,r[15]-(kind==2?absd(r[18]):0)));angular(s,n,i,j,sub(next,ang));ang=next;store(r+22,ang);}}
  double rate=kind==2?dot(sub(omega(s,n,j),omega(s,n,i)),u):dot(relative(s,n,i,j,a,b),u);double target=max(r[16],min(r[17],rate)),d=mass(kind==2?A:K,u);
  if(d>0){double cap=max(0,kind==2?r[15]-norm(ang):r[14]-norm(lin)),next=max(-cap,min(cap,r[18]+(target-rate)/d));V dj=mul(u,next-r[18]);if(kind==2)angular(s,n,i,j,dj);else linear(s,n,i,j,a,b,dj);r[18]=next;}
 return 0;
}
static int solve_core(double *s,int n,double *rows,int count,int iterations,const unsigned *indices,double *bias){
 for(int it=0;it<iterations;it++)for(int k=0;k<count;k++){int index=indices?indices[k]:k;double *r=rows+43*index;int kind=(int)r[2],i=(int)r[0],j=(int)r[1];double *b=bias&&kind>=1&&kind<=3?bias+8*index:0;double before=b?kinetic(s,n,i)+kinetic(s,n,j):0;int status=solve_row(s,n,r,b);if(status)return status;if(b){double d=kinetic(s,n,i)+kinetic(s,n,j)-before;b[6]+=max(0,d);b[7]+=d;}}
 return 0;
}

__attribute__((export_name("solve"))) int solve(double *s,int n,double *rows,int count,int iterations){return solve_core(s,n,rows,count,iterations,0,0);}
__attribute__((export_name("solve_rows"))) int solve_rows(double *s,int n,double *rows,int count,int iterations,const unsigned *indices){return solve_core(s,n,rows,count,iterations,indices,0);}
__attribute__((export_name("solve_equilibrium"))) int solve_equilibrium(double *s,int n,double *rows,int count,int iterations,double *bias){return solve_core(s,n,rows,count,iterations,0,bias);}
// ACCELERATOR: ordered sweep over exact JS-prepared AABB endpoints.
// Input rows: original index, fixed flag, lo[3], hi[3]. Output uint32 pairs.
__attribute__((export_name("sweep_pairs"))) int sweep_pairs(double *a,int n,unsigned *out,int cap,unsigned *work){
 int count=0;unsigned steps=0;
 for(int i=0;i<n;i++)for(int j=i+1;j<n;j++){
  steps++;double *x=a+8*i,*y=a+8*j;if(y[2]>x[5])break;
  if(x[1]!=0&&y[1]!=0)continue;
  if(x[3]<=y[6]&&y[3]<=x[6]&&x[4]<=y[7]&&y[4]<=x[7]){
   if(count>=cap)return -1;
   unsigned u=(unsigned)x[0],v=(unsigned)y[0];out[2*count]=u<v?u:v;out[2*count+1]=u<v?v:u;count++;
  }
 }
 *work=steps;return count;
}

// Free flight batch: native JS provides the validated unit-step quaternion
// (same hypot/trigonometry as the reference) and exact time coefficients.
// Rows contain position, velocity, current q, step q. Results replace p,v,q.
__attribute__((export_name("flight_batch"))) void flight_batch(double *rows,int n,double h,double half_h2,double gx,double gy,double gz){
 V g=v(gx,gy,gz);
 for(int i=0;i<n;i++){
  double *r=rows+14*i;V p=load(r),u=load(r+3),b=load(r+7),a=load(r+11);double aw=r[10],bw=r[6];
  store(r,add(p,add(mul(u,h),mul(g,half_h2))));store(r+3,add(u,mul(g,h)));
  r[6]=aw*bw-dot(a,b);store(r+7,add(add(mul(a,bw),mul(b,aw)),cross(a,b)));
 }
}

// CONTINUUM: axes are normalized in JS using the reference hypot operation.
// Preserve candidate ordering, strict comparisons and radius arithmetic.
static inline double box_radius(double *axes,double *half,V n){
 return ((0+half[0]*absd(dot(n,load(axes))))+half[1]*absd(dot(n,load(axes+3))))+half[2]*absd(dot(n,load(axes+6)));
}
__attribute__((export_name("box_sat"))) int box_sat(double *data,int count,int separating){
 V d=load(data),best=v(0,0,0);double *aa=data+3,*bb=data+12,*ha=data+21,*hb=data+24,*cs=data+27;
 double value=separating?-1.7976931348623157e308:1.7976931348623157e308;
 for(int i=0;i<count;i++){V n=load(cs+3*i);double p=dot(d,n);
  if(separating){double gap=absd(p)-box_radius(aa,ha,n)-box_radius(bb,hb,n);if(gap>value)value=gap;}
  else{if(p<0)n=mul(n,-1);double depth=box_radius(aa,ha,n)+box_radius(bb,hb,n)-dot(d,n);if(depth<0)return 0;if(depth<value){value=depth;best=n;}}
 }
 data[72]=value;store(data+73,best);return 1;
}
// Clip the ordered incident polygon against four supplied reference planes.
// The final duplicate test remains native JS (hypot-based).
__attribute__((export_name("clip_face"))) int clip_face(double *data){
 V a[16],b[16];int count=4;for(int i=0;i<4;i++)a[i]=load(data+3*i);
 for(int j=0;j<4;j++){V n=load(data+12+4*j);double d=data[15+4*j];int next=0;
  for(int i=0;i<count;i++){V x=a[i],y=a[(i+1)%count];double da=dot(x,n)-d,db=dot(y,n)-d;
   if(da<=0){if(next>=16)return -1;b[next++]=x;}
   if((da<0&&db>0)||(da>0&&db<0)){if(next>=16)return -1;b[next++]=add(x,mul(sub(y,x),da/(da-db)));}
  }
  count=next;for(int i=0;i<count;i++)a[i]=b[i];
 }
 V face=load(data+28),n=load(data+31);int out=0;
 for(int i=0;i<count;i++){double depth=-dot(sub(a[i],face),n);if(depth>=-1e-10){double positive=max(0,depth);store(data+34+4*out,add(a[i],mul(n,positive*.5)));data[37+4*out]=positive;out++;}}
 return out;
}
__attribute__((export_name("project_pair"))) void project_pair(double *data,double wa,double wb,double depth,double slop){
 V n=load(data+6);double d=.8*max(0,depth-slop)/(wa+wb);
 store(data,sub(load(data),mul(n,d*wa)));store(data+3,add(load(data+3),mul(n,d*wb)));
}

// Independent current-position box tests; never batch sequential projections.
__attribute__((export_name("box_sat_batch"))) void box_sat_batch(double *data,int count){
 for(int i=0;i<count;i++){double *d=data+78*i;d[77]=box_sat(d,(int)d[76],0);}
}

// Exact per-solve kinetic-energy memoization. Reuse only after a row that
// left the body's cached kinetic value valid, invalidate on every other row.
__attribute__((export_name("solve_equilibrium_cached"))) int solve_equilibrium_cached(double *s,int n,double *rows,int count,int iterations,double *bias){
 if(n<1||n>2048)return 6;
 double cache[2048];unsigned char valid[2048];
 for(int i=0;i<n;i++)valid[i]=0;
 for(int it=0;it<iterations;it++)for(int k=0;k<count;k++){
  double *r=rows+43*k;int kind=(int)r[2],i=(int)r[0],j=(int)r[1];double *b=kind>=1&&kind<=3?bias+8*k:0;
  if(i<0||j<0||i>=n||j>=n)return 6;
  double before=0;
  if(b){if(!valid[i])cache[i]=kinetic(s,n,i);if(!valid[j])cache[j]=kinetic(s,n,j);before=cache[i]+cache[j];}
  int status=solve_row(s,n,r,b);if(status)return status;
  if(b){cache[i]=kinetic(s,n,i);cache[j]=kinetic(s,n,j);valid[i]=valid[j]=1;double d=cache[i]+cache[j]-before;b[6]+=max(0,d);b[7]+=d;}
  else{valid[i]=valid[j]=0;}
 }
 return 0;
}
