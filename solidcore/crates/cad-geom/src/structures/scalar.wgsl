// Scalar grid sampler. Coordinates are relative to the first site of the slab.
@group(0) @binding(0) var<storage, read> h: array<f32>;
@group(0) @binding(1) var<storage, read> a: array<f32>;
@group(0) @binding(2) var<storage, read> b: array<f32>;
@group(0) @binding(3) var<storage, read_write> out_grid: array<f32>;

fn xyz(k:u32)->vec3f { return vec3f(h[k],h[k+1u],h[k+2u]); }
fn site(i:u32,second:bool)->f32 {
 if second {return b[i];}
 return a[i];
}
fn bilinear(i:u32,n:u32,t:vec2f,second:bool)->f32 {
 let row0=mix(site(i,second),site(i+1u,second),t.x);
 let row1=mix(site(i+n,second),site(i+n+1u,second),t.x);
 return mix(row0,row1,t.y);
}
fn sample_grid(p:vec3f,k:u32,second:bool)->f32 {
 let delta=xyz(k+3u);
 let size=xyz(k+6u);
 let q=(p-xyz(k))/delta;
 if any(q<vec3f(0.)) || any(q>=size-vec3f(1.)) {return -max(delta.x,max(delta.y,delta.z));}
 let ijk=vec3u(q);
 let t=fract(q);
 let nx=u32(size.x);
 let plane=nx*u32(size.y);
 let i=ijk.x+nx*ijk.y+plane*ijk.z;
 return mix(bilinear(i,nx,t.xy,second),bilinear(i+plane,nx,t.xy,second),t.z);
}
// Evaluate the same sum of separable Fourier products as the CPU field.
// a stores coefficient, X, Y and Z basis index for each term. Derivatives
// use the product rule without dividing by a potentially zero factor.
fn periodic(p:vec3f)->vec4f {
 let s=sin(p);
 let c=cos(p);
 let s2=sin(2.*p);
 let c2=cos(2.*p);
 let s3=sin(3.*p);
 let c3=cos(3.*p);
 var basis=array<vec3f,7>(vec3f(1.),s,s2,s3,c,c2,c3);
 var deriv=array<vec3f,7>(vec3f(0.),c,2.*c2,3.*c3,-s,-2.*s2,-3.*s3);
 var field=vec4f(0.);
 for(var k=0u;k+3u<arrayLength(&a);k+=4u){
   let i=u32(a[k+1u]);
   let j=u32(a[k+2u]);
   let l=u32(a[k+3u]);
   let x=basis[i].x;
   let y=basis[j].y;
   let z=basis[l].z;
   field+=a[k]*vec4f(deriv[i].x*y*z,x*deriv[j].y*z,x*y*deriv[l].z,x*y*z);
 }
 field.w-=h[11];
 return field;
}

fn tpms(q:vec3f,radius:f32)->f32 {
 let tau=6.283185307179586;
 let pitch=h[10];
 let p=fract(q)*tau;
 var f=periodic(p);
 let initial=f.w;
 if h[20]!=0. {
   return h[20]*pitch*initial/(tau*max(length(f.xyz),0.01));
 }
 var delta=vec3f(0.);
 var score=1000.;
 var result=0.;
 for(var j=0u;j<6u;j++){
   let norm2=dot(f.xyz,f.xyz);
   if norm2<1e-6 {return 0.;}
   var next=f.xyz*((dot(delta,f.xyz)-f.w/tau)/norm2);
   var shift=next-delta;
   let size=length(shift);
   if size>0.1 {shift*=0.1/size;next=delta+shift;}
   if size<1e-8 {break;}
   f=periodic(p+next*tau);
   let err=abs(f.w)/(tau*max(length(f.xyz),0.01));
   let loss=err+0.05*length(shift);
   if loss<score {
     score=loss;
     let crossed=f.w*initial<0.;
     let travel=length(next)+select(err,-err,crossed);
     // Resolve a bracketed crossing or an ill-conditioned tangent in f64.
     result=select(radius-pitch*travel,0.,(crossed && err>1e-5) || err>1e-3);
   }
   if err<1e-8 && size<1e-5 {break;}
   delta=next;
 }
 return result;
}

fn diamond(q:vec3f)->f32 {
 var corners=array<vec3f,4>(vec3f(0.),vec3f(0.,0.5,0.5),vec3f(0.5,0.,0.5),vec3f(0.5,0.5,0.));
 var best=1.;
 for(var i=0u;i<4u;i++){
   for(var j=0u;j<4u;j++){
     let axis=vec3f(1.)-4.*corners[j];
     let midpoint=corners[i]+0.125*axis;
     let d=q-midpoint-round(q-midpoint);
     let t=clamp(dot(d,axis)/3.,-0.125,0.125);
     best=min(best,length(d-axis*t));
   }
 }
 return best;
}

// A finite beam can cross a cell boundary. Each component of its
// midpoint-relative closest image lies in [-1,1], giving eight candidates.
fn beam_graph(q:vec3f)->f32 {
 if arrayLength(&a)==1u {
   let d=fract(q)-vec3f(0.5);
   return min(length(d.xy),min(length(d.xz),length(d.yz)));
 }
 var best=3.;
 for(var i=0u;i+5u<arrayLength(&a);i+=6u){
   let start=vec3f(a[i],a[i+1u],a[i+2u]);
   let end=vec3f(a[i+3u],a[i+4u],a[i+5u]);
   let dir=end-start;
   let u=fract(q-0.5*(start+end));
   for(var k=0u;k<8u;k++){
     let p=u-vec3f(vec3u(k&1u,(k>>1u)&1u,(k>>2u)&1u));
     let d=p-clamp(dot(p,dir)/dot(dir,dir),-0.5,0.5)*dir;
     best=min(best,dot(d,d));
   }
 }
 return sqrt(best);
}

// Domain integer lattice hash, with wrapping u32 multiplication.
fn noise(p:vec3i)->f32 {
 var hash=12345u;
 for(var j=0u;j<3u;j++){
   hash=(hash^bitcast<u32>(p[j]))*0x85ebca6bu;
   hash^=hash>>13u;
 }
 return f32(hash)/4294967295.;
}
fn jittered(op:u32,q:vec3f)->f32 {
 var d=vec3f(10.);
 let base=vec3i(floor(q));
 for(var i=0u;i<27u;i++){
   let k=base+vec3i(vec3u(i/9u,(i/3u)%3u,i%3u))-vec3i(1);
   let shift=vec3f(noise(k),noise(k.yzx+vec3i(0,0,7)),noise(k.zxy+vec3i(0,0,13)));
   let v=q-vec3f(k)-vec3f(0.25)-0.5*shift;
   let r=dot(v,v);
   if r<d.x {d=vec3f(r,d.xy);}
   else if r<d.y {d=vec3f(d.x,r,d.y);}
   else {d.z=min(d.z,r);}
 }
 d=sqrt(d);
 switch op {
   case 32u: {return 0.7-d.x;}
   case 33u: {return (d.y-d.x)*0.5;}
   case 34u: {return 0.55-d.x;}
   default: {return d.y-d.x;}
 }
}
// Distance to the nearest edge of the jittered cells, as cells::edge_distance.
// Ill-conditioned triples return zero, to be resolved on the CPU.
fn cell_edges(q:vec3f)->f32 {
 var near=array<vec4f,10>();
 for(var i=0u;i<10u;i++){near[i]=vec4f(0.,0.,0.,1e9);}
 let base=vec3i(floor(q));
 for(var i=0u;i<27u;i++){
   let k=base+vec3i(vec3u(i/9u,(i/3u)%3u,i%3u))-vec3i(1);
   let shift=vec3f(noise(k),noise(k.yzx+vec3i(0,0,7)),noise(k.zxy+vec3i(0,0,13)));
   let s=vec3f(k)+vec3f(0.25)+0.5*shift-q;
   var item=vec4f(s,dot(s,s));
   for(var j=0u;j<10u;j++){
     if item.w<near[j].w {let old=near[j];near[j]=item;item=old;}
   }
 }
 let first=sqrt(near[0].w);
 var best=9.;
 for(var c=2u;c<10u;c++){
   if sqrt(near[c].w)-first>=2.*best {break;}
   for(var b=1u;b<c;b++){
     for(var a0=0u;a0<b;a0++){
       let sa=near[a0];
       let nb=near[b]-sa;
       let nc=near[c]-sa;
       let along=cross(nb.xyz,nc.xyz);
       let size=dot(along,along);
       if size<1e-4 {return 0.;}
       let foot=(cross(nc.xyz,along)*nb.w+cross(along,nb.xyz)*nc.w)*(0.5/size);
       let gap=dot(foot,foot);
       if gap>=best*best {continue;}
       var low=-1e9;
       var high=1e9;
       for(var k=0u;k<10u;k++){
         if k==a0 || k==b || k==c {continue;}
         let n=near[k]-sa;
         let slope=dot(n.xyz,along);
         let room=0.5*n.w-dot(n.xyz,foot);
         if abs(slope)<1e-6 {if room<0. {low=1e9;}}
         else if slope>0. {high=min(high,room/slope);}
         else {low=max(low,room/slope);}
       }
       if low<=high {
         let t=min(max(0.,low),high);
         best=min(best,sqrt(gap+t*t*size));
       }
     }
   }
 }
 return best;
}
fn weighted_sites(q:vec3f)->f32 {
 var first=100.;
 var second=100.;
 for(var i=0u;i<32u;i+=4u){
   let v=(q-vec3f(a[i],a[i+1u],a[i+2u]))*0.5;
   let d=2.*abs(v-round(v));
   let power=dot(d,d)-a[i+3u];
   if power<first {
     second=min(first,power+4.*(1.-max(d.x,max(d.y,d.z))));
     first=power;
   } else {second=min(second,power);}
 }
 return second-first;
}
fn foam(q:vec3f)->f32 {
 let base=vec3i(round(q));
 var sum=0.;
 var mass=0.;
 for(var i=0u;i<27u;i++){
   let k=base+vec3i(vec3u(i/9u,(i/3u)%3u,i%3u))-vec3i(1);
   let d=q-vec3f(k);
   let window=vec3f(1.)-d*d/2.25;
   let weight=exp(-1.5*d*d)*window*window;
   let w=weight.x*weight.y*weight.z;
   sum+=w*(noise(k)-0.5);
   mass+=w;
 }
 return sum/mass;
}
// The iterative solvers prepare 16^3 periodic samples once on CPU.
// Wrap the upper neighbour at each seam, including at negative pitches.
fn porous_tile(q:vec3f)->f32 {
 let uvw=fract(0.5*q)*16.;
 let base=vec3u(uvw);
 let t=fract(uvw);
 var sum=0.;
 for(var i=0u;i<8u;i++){
   let corner=vec3u(i&1u,(i>>1u)&1u,(i>>2u)&1u);
   let k=(base+corner)%vec3u(16u);
   let weight=select(vec3f(1.)-t,t,corner!=vec3u(0u));
   sum+=weight.x*weight.y*weight.z*a[k.x+16u*(k.y+16u*k.z)];
 }
 return sum;
}

// The finite solver stores consecutive Z samples, then Y rows, then X
// planes. Clamp both ends to the actual solver domain instead of wrapping.
fn finite_pores(q:vec3f)->f32 {
 let n=vec3u(xyz(21u));
 let pos=clamp((q+xyz(27u))*xyz(24u),vec3f(0.),vec3f(n-vec3u(1u)));
 let base=min(vec3u(pos),n-vec3u(2u));
 let t=pos-vec3f(base);
 let k=(base.x*n.y+base.y)*n.z+base.z;
 return h[30]+mix(bilinear(k,n.z,t.zy,false),bilinear(k+n.y*n.z,n.z,t.zy,false),t.x);
}

// Research graphs use the original unwrapped edge vector and a single
// midpoint-relative image. Resolve image changes on the CPU at ties.
fn graph_distance(q:vec3f)->f32 {
 let p=fract(q);
 var best=3.;
 for(var i=0u;i+5u<arrayLength(&a);i+=6u){
   let r=p-vec3f(a[i],a[i+1u],a[i+2u]);
   let d=r-round(r);
   if any(abs(d)>vec3f(0.4999)) {return -1.;}
   let dir=vec3f(a[i+3u],a[i+4u],a[i+5u]);
   let delta=d-clamp(dot(d,dir)/dot(dir,dir),-0.5,0.5)*dir;
   best=min(best,dot(delta,delta));
 }
 return sqrt(best);
}

// Mirror the closest cell corner into one octant, then sort the components
// for lattice families symmetric under permutation of the axes.
fn lattice(op:u32,q:vec3f,radius:f32)->f32 {
 let pitch=h[10];
 let d=abs(q-round(q));
 let u=min(d.x,min(d.y,d.z));
 let w=max(d.x,max(d.y,d.z));
 let v=max(min(d.x,d.y),min(max(d.x,d.y),d.z));
 let diff=d-d.yzx;
 let bcc=sqrt(dot(diff,diff)/3.);
 let cubic=length(vec2f(u,v));
 let root=0.7071067811865476;
 let fcc=length(vec2f(u,(v-w)*root));
 let pole=length(d.xy);
 var dist=bcc;
 switch op {
   case 12u: {dist=cubic;}
   case 13u: {dist=fcc;}
   case 14u: {dist=min(bcc,pole);}
   case 15u: {dist=min(fcc,pole);}
   case 16u: {dist=min(fcc,length(vec2f(0.5-w,(u+v-0.5)*root)));}
   case 17u: {
      dist=min(length(vec2f(u,(v+w-0.75)*root)),length(vec2f(0.5-w,(u+v-0.25)*root)));
   }
   case 18u: {
      let bend=d.xy-vec2f(0.6*d.z);
      let t=bend-round(bend);
      dist=min(pole,min(length(vec2f(d.y,t.x)),length(vec2f(d.x,t.y))));
   }
   case 19u: {dist=min(bcc,cubic);}
   case 20u: {dist=min(bcc,min(cubic,fcc));}
   case 21u: {dist=min(bcc,fcc);}
   case 22u: {
      let t=clamp((u+1.-v-w)/3.,0.,0.25);
      dist=length(vec3f(u-t,v-0.5+t,w-0.5+t));
   }
   case 23u: {
      dist=min(length(vec2f((d.x-d.y)*root,d.z)),min(pole,length(vec2f(0.5)-d.xy)));
   }
   case 24u: {
      // At half-cell ties the host rounds away from zero. Near a wrap
      // re-evaluate in f64 so ties and discontinuous tangents agree.
      if min(min(d.x,d.y),0.5-max(d.x,d.y))<0.0001 {return 0.;}
      let s=q.xy-round(q.xy);
      let t=abs(0.36*fract(q.xy)+0.9329523031752481*vec2f(s.y,-s.x)-vec2f(0.18));
      let ring=min(abs(pole-0.18),min(t.x,t.y));
      dist=min(length(vec2f(ring,d.z)),length(s-vec2f(0.18,0.)));
   }
   case 25u: {dist=diamond(q);}
   case 28u: {dist=beam_graph(q);}
   case 29u: {dist=porous_tile(q);}
   case 31u,32u,33u,34u,35u: {
      // At a cell plane the discrete 3x3x3 search neighbourhood changes.
      if u<0.0001 {return 0.;}
      if op==31u {dist=cell_edges(q);} else {dist=jittered(op,q);}
   }
   case 36u: {dist=weighted_sites(q);}
   case 37u: {dist=foam(q);}
   case 38u: {dist=finite_pores(q);}
   case 39u: {
      dist=graph_distance(q);
      if dist<0. {return 0.;}
   }
   case 26u,27u: {
      let delta=u+v+w-0.75-select(0.,0.125,op==27u);
      dist=min(select(u,0.5-w,delta<=0.),abs(delta)/sqrt(3.));
   }
   default: {}
 }
 return radius-pitch*dist;
}

fn material(op:u32,p:vec3f)->f32 {
 var local=p+xyz(7u);
 var radius=h[12];
 let calibrated=arrayLength(&h)==23u;
 var level=0.;
 if arrayLength(&h)>=21u {
   let axis=u32(h[13]);
   if axis==0u {local=local.yzx;}
   if axis==1u {local=local.zxy;}
   var t=local.z/h[14];
   if t<0. || t>1. {return 0.;}
   if h[15]!=0. {t=1.-t;}
   if h[16]==1. {t=t*t*(3.-2.*t);}
   if h[16]==2. {t=t*t;}
   if calibrated {level=mix(h[21],h[22],t);}
   radius*=1.+h[17]*t;
   local=vec3f(local.x*h[19]-local.y*h[18],local.x*h[18]+local.y*h[19],local.z);
 }
 let q=local/h[10];
 if calibrated {
   // Percentile density is defined on the raw nodal field. A projected
   // sheet distance would move the contour when the gradient changes.
   if op==8u {
     let tau=6.283185307179586;
     let value=periodic(q*tau).w;
     let score=level-select(value,abs(value),h[20]==0.);
     return select(score,-score,h[20]>0.)*(h[10]/tau);
   }
   return lattice(op,q,level*h[10]);
 }
 if op==8u {return tpms(q,radius);}
 return lattice(op,q,radius);
}

fn node_point(k:u32)->vec3f {
 return vec3f(a[k],a[k+1u],a[k+2u]);
}
fn edge_point(k:u32)->vec3f {
 return vec3f(b[k],b[k+1u],b[k+2u]);
}
fn section_gap(radius:f32,side:f32,normal:f32,wall:f32)->f32{
 let r=radius-wall;
 let half_width=radius*h[11]-wall;
 if h[13]==2. {return min(half_width-side,r-normal);}
 return r-length(vec2f(normal,side*r/half_width));
}
// Implicit cross section in the transported local frame. The third
// component gives a rounded continuation beyond the segment endpoints.
fn section_field(r:f32,xy:vec2f,axial:f32,wall:f32)->f32 {
 let half_size=vec2f(r*h[11],r)-vec2f(wall);
 let scale=min(half_size.x,half_size.y);
 let u=xy/half_size;
 let cross2=select(dot(u,u),max(u.x*u.x,u.y*u.y),h[13]==2.);
 let z=axial/scale;
 return (1.-cross2-z*z)*scale*0.5;
}
fn transported_gap(k:u32,p:vec3f,rel:vec3f,dir:vec3f)->vec2f {
 let len=length(dir);
 let axis=dir/len;
 let side=edge_point(k+6u);
 let xy=vec2f(dot(rel,side),dot(rel,cross(axis,side)));
 let along=dot(rel,axis);
 let pos=clamp(along,0.,len);
 let r=b[k+9u]+b[k+10u]*(pos/len);
 var outer=section_field(r,xy,along-pos,0.);
 var inner=-h[10];
 if h[12]>0. {inner=section_field(r,xy,along-pos,h[12]);}
 for(var end=0u;end<2u;end++){
   let id=u32(b[k+11u+end]);
   if id==0u {continue;}
   let tip=u32(h[14])+7u*(id-1u);
   let shared_tip=b[tip+6u]!=0.;
   let overlap=select(0.,min(0.5*h[10],r*min(h[11],1.)),shared_tip);
   outer=min(outer,overlap-dot(p-edge_point(tip),edge_point(tip+3u)));
   if !shared_tip && h[12]>0. {
     let axial=along-clamp(along,-h[10],len+h[10]);
     inner=max(inner,section_field(r,xy,axial,h[12]));
   }
 }
 return vec2f(outer,inner);
}
fn yarn(p:vec3f)->f32 {
 var outer=-h[10];
 var inner=outer;
 var i=0u;
 let transported=arrayLength(&h)==15u;
 // Bound per-thread work for pathological bundles. The host resamples
 // individual misses in f64 before triangulating the result.
 for(var visit=0u;visit<512u;visit++){
   let node=i*9u;
   if node>=arrayLength(&a) {return min(outer,-inner);}
   if any(p<node_point(node)) || any(p>node_point(node+3u)){
      i=u32(a[node+8u]);
      continue;
   }
   i+=1u;
   let end=u32(a[node+7u]);
   for(var edge=u32(a[node+6u]);edge<end;edge++){
      let k=edge*select(11u,13u,transported);
      let rel=p-edge_point(k);
      let dir=edge_point(k+3u);
      let length2=dot(dir,dir);
      if transported {
        if length2<=0. {return 0.;}
        let pair=transported_gap(k,p,rel,dir);
        outer=max(outer,pair.x);
        inner=max(inner,pair.y);
        continue;
      }
      var t=0.;
      if length2>0. {t=clamp(dot(rel,dir)/length2,0.,1.);}
      let delta=rel-dir*t;
      let r=b[k+9u]+t*b[k+10u];
      if h[13]==0. {
        let gap=r-length(delta);
        outer=max(outer,gap);
        if h[12]>0. {inner=max(inner,gap-h[12]);}
      } else {
        let axis=edge_point(k+6u);
        let side=dot(delta,axis);
        let normal=length(delta-axis*side);
        outer=max(outer,section_gap(r,abs(side),normal,0.));
        if h[12]>0. {inner=max(inner,section_gap(r,abs(side),normal,h[12]));}
      }
   }
 }
 return 0.;
}
@compute @workgroup_size(128)
fn main(@builtin(global_invocation_id) id: vec3u) {
 if id.x>=arrayLength(&out_grid){return;}
 let i=id.x+u32(h[0]); let nx=u32(h[1]); let ny=u32(h[2]);
 let p=vec3f(vec3u(i%nx,(i/nx)%ny,i/(nx*ny)))*xyz(3u);
 let op=u32(h[6]);
 var value=0.;
 if op==30u {value=yarn(p+xyz(7u));}
 else if op>=8u { value=material(op,p); } else if op<4u {
 value=sample_grid(p,7u,false);
 if op!=0u {
 let other=sample_grid(p,16u,true);
 if op==1u {value=max(value,other);}
 if op==2u {value=min(value,-other);}
 if op==3u {value=min(value,other);}
 }
 } else {
 let d=p-xyz(7u);
 let r=h[10];
 if op==4u {let e=min(d,xyz(10u)-d);value=min(e.x,min(e.y,e.z));}
 if op==5u {value=r-length(d);}
 if op==6u {value=h[11]-length(vec2f(length(d.xy)-r,d.z));}
 if op==7u {
 let axis=xyz(13u);
 let z=dot(d,axis);
 let height=h[12];let diff=h[11]-r;
 let side=((r-length(d-axis*z))*height+z*diff)/length(vec2f(height,diff));
 value=min(side,min(z,height-z));
 }
 }
 out_grid[id.x]=value;
}
