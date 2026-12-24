#include <metal_stdlib>
#include <metal_raytracing>
using namespace metal;
using namespace raytracing;
constant float pi=3.14159265;
struct Frame {
    float4 eye,right,up,forward,sun,lightX,lightY,viewport,settings;
    float4 wake[64];
    float4 driveInfo, cars[24];
    float4 driver, controls, instruments, lamps[12], roots[24];
    float4 signals;
    // Street lighting that follows the clock (src/street_sky.hpp). live.x is 0 for the filmed dusk.
    float4 live;            // on, exposure, haze, cloud
    float4 beam;            // sunlight, night from 0 to 1
    float4 bounce;          // light off sunlit streets, share of rooms with lights on
    float4 glow;            // the city's own glow in the sky
    float4 azimuth;         // unit direction of the sun over the ground, sine of its elevation
    float4 moon;            // direction, hour of the day in Perth
    float4 region;          // west and north edge of the street maps, one over their size
    float4 nearX,nearY,nearC; // close shadow map: axes with half extents, centre
    float4 sh[9];
    float4 pose;            // roll of the driver's own car, near plane, frames settled, accumulating
    float4 bulk[24];        // half width, half length, lights on, height of each entry in cars
    float4 puffs[8];        // smoke: centre, then radius in 64ths of a metre plus density
    float4 wasEye,wasRight,wasUp,wasForward,wasDriver; // the camera and car one frame ago, with the car's pitch and roll
                                                       // in the spare corners of wasEye and wasForward
    float4 bore;            // map of the tunnel: west and north edge, one over its size
    float4 boreLight;       // brightness of its lamps, daylight, how far eyes have got used to it, depth of the eye in it
    float4 portX,portY,portC; // shadow map of the people close by: axes with half extents, centre
};
struct Vertex {float4 p,n,uv,c;};
struct Instance {float4 pos,tint;};
struct Interpolants {
    float4 pos [[position]];
    float3 world;
    float3 before; // the same point one frame ago
    float4 normal;
    float4 albedo;
    float2 uv;
    float kind [[flat]];
    float code [[flat]];
    float4 wall [[flat]];
};
struct Surface {
    half4 base [[color(0)]];
    half4 normal [[color(1)]];
    half4 extra [[color(2)]];
    half2 motion [[color(3)]];
};
// Leaves, letters, hair and rubber leave holes in their triangles. Everything else is drawn by a
// pipeline without them, so that the GPU can skip hidden surfaces before shading.
constant bool holes [[function_constant(0)]];
void pierce(){if(holes)discard_fragment();}
float hash21(float2 p){
    float3 h=fract(p.xyx*float3(.1031,.1030,.0973));
    h+=dot(h,h.yzx+33.33);
    return fract((h.x+h.y)*h.z);
}
float noise(float2 p){
    float2 i=floor(p),f=fract(p);f=f*f*(3.-2.*f);
    return mix(mix(hash21(i),hash21(i+float2(1,0)),f.x),mix(hash21(i+float2(0,1)),hash21(i+1.),f.x),f.y);
}
float sq(float a){return a*a;}
float pow4(float a){float b=a*a;return b*b;}
float pow5(float a){float b=a*a;return b*b*a;}
float3 unit(float3 v){return v*rsqrt(max(1.e-12f,dot(v,v)));}
float3 sunCoord(float3 p,constant Frame &f){
    p-=f.driveInfo.x>1.?float3(f.driver.x, f.driver.y+32., f.driver.z):f.driveInfo.x>0.?float3(580,30,-50):float3(0,90,200);
    return float3(dot(p,f.lightX.xyz)/f.lightX.w,dot(p,f.lightY.xyz)/f.lightY.w,.5+dot(p,f.sun.xyz)/26000.);
}
float3 transform(float3 p,float angle){
    float s=sin(angle),c=cos(angle);
    return float3(c*p.x-s*p.z,p.y,s*p.x+c*p.z);
}
// The wheel hubs are encoded in the car template's UV channels. Roll
// about the local axle before rotating the whole vehicle to its heading.
void rollWheel(thread Vertex &a,constant Frame &f){
    if(a.uv.z>-101. || a.uv.x<=0.)return;
    float4 car=f.cars[int(-101.-a.uv.z)];
    float angle=sign(car.w)*(-car.x)*1.073/(a.uv.x-2.46);
    float2 v=a.p.yz-a.uv.xy,n=a.n.yz;
    float s=sin(angle),c=cos(angle);
    a.p.yz=a.uv.xy+c*v+s*float2(-v.y,v.x);
    a.n.yz=c*n+s*float2(-n.y,n.x);
}
float2 spin(float2 v,float angle){
    return v*cos(angle)+float2(-v.y,v.x)*sin(angle);
}
// Negative instance scale selects the live fleet. Part numbers on the
// interior mesh select the steering column and the two instrument needles.
void localPose(thread Vertex &a,thread Instance &obj,constant Frame &f){
    if(obj.pos.w<0.){
        if(a.uv.x>0.){
            float angle=-obj.tint.y/(a.uv.x-2.46);
            a.p.yz=a.uv.xy+spin(a.p.yz-a.uv.xy,angle);
            a.n.yz=spin(a.n.yz,angle);
            if(a.uv.y<0.){
                float2 pivot=float2(sign(a.p.x)*(a.uv.x-2.46+.469),a.uv.y);
                a.p.xz=pivot+spin(a.p.xz-pivot,obj.tint.z);
                a.n.xz=spin(a.n.xz,obj.tint.z);
            }
        }
        if(obj.pos.w< -2.5 && a.p.w==14.)a.n.w=0.;
        else if(a.p.w==14. && a.c.r>a.c.g*2.){
            float braking=obj.pos.w< -1.5?f.controls.w:float(obj.pos.w< -1.);
            a.n.w*=1.+4.*braking;
        }
        a.p.y-=2.46;
        a.p.yz=spin(a.p.yz,obj.tint.w);
        a.n.yz=spin(a.n.yz,obj.tint.w);
        obj.tint.yzw=1.;
        obj.pos.w=1.;
    }else if(a.uv.z==-50.){
        float part=a.uv.w;
        if(part>0.){
            float2 pivot=float2(.308,1.);
            float angle=-f.controls.x;
            if(part>1.){
                pivot=float2(part==2.?.207:.409,.958);
                float t=part==3.?f.instruments.y:f.instruments.x;
                angle=(.5-saturate(t))*4.3633;
            }
            a.p.xy=pivot+spin(a.p.xy-pivot,angle);
            a.n.xy=spin(a.n.xy,angle);
            if(part==1.){
                // The wheel turns about a raked steering column. Gauge needles
                // use independent axes on the instrument panel behind it.
                float2 hub=float2(1.,-.116);
                a.p.yz=hub+spin(a.p.yz-hub,-.265);
                a.n.yz=spin(a.n.yz,-.265);
            }
        }
        a.p.xy=spin(a.p.xy,-f.pose.x);
        a.n.xy=spin(a.n.xy,-f.pose.x);
        a.p.yz=spin(a.p.yz,f.controls.z);
        a.n.yz=spin(a.n.yz,f.controls.z);
        obj.pos=float4(f.driver.xyz,1.);
        obj.tint=float4(f.driver.w,1.,1.,1.);
        a.uv.zw=0.;
    }else rollWheel(a,f);
}
float3 worldPoint(Vertex a,Instance obj,constant Frame &f){
    float time=f.eye.w;
    if(a.uv.z<=-101.) {
        float4 car=f.cars[int(-101.-a.uv.z)];
        float2 q=a.p.xz;
        float2 xz=car.xy+q*car.z+float2(-q.y,q.x)*car.w;
        return float3(xz.x,a.p.y,xz.y);
    }
    float3 p=transform(a.p.xyz,obj.tint.x)*obj.pos.w+obj.pos.xyz;
    if(a.c.w>1000.){
        // Each instance wraps at the edge of the Narrows deck as a whole car.
        float z0=a.c.w-1000.;
        float z1=200.+340.*fract((z0-200.+time*a.uv.w)/340.);
        float2 u=(float2(z0,z1)-189.)/359.;
        p.xz+=a.uv.zw*((z1-z0)/a.uv.w);
        p.y+=18.4*(u.y*(1.-u.y)-u.x*(1.-u.x));
    }else if(any(a.uv.zw!=0)){
        float elapsed=f.driveInfo.x>1.?40.-abs(fmod(time,80.)-40.):time;
        p+=float3(a.uv.z,a.c.w,a.uv.w)*elapsed;
    }
    if(a.p.w==6. && a.n.w>0.)p.x+=a.n.w*.045*sin(time*1.9+dot(p,float3(.19,.5,.1)));
    if(a.p.w==57. && a.n.w<-50.){ // the hands of the street clocks, about the middle of their dials
        float turn=2.*pi*(a.n.w<-91.5?fract(f.moon.w):f.moon.w/12.),s=sin(turn),c=cos(turn);
        float2 q=float2(a.uv.x*c+a.uv.y*s,a.uv.y*c-a.uv.x*s)-a.uv.xy;
        p+=float3(a.n.z*q.x,q.y,-a.n.x*q.x);
    }
    return p;
}
// The close shadow map is centred on the viewer and keeps poles, people and wheels crisp.
vertex float4 nearLightVertex(uint i [[vertex_id]],uint k [[instance_id]],device const Vertex *v [[buffer(0)]],
                              device const Instance *instances [[buffer(1)]],constant Frame &f [[buffer(2)]]){
    Vertex a=v[i]; Instance inst=instances[k]; localPose(a,inst,f);
    float3 p=worldPoint(a,inst,f)-f.nearC.xyz;
    return float4(dot(p,f.nearX.xyz)/f.nearX.w,dot(p,f.nearY.xyz)/f.nearY.w,.5+dot(p,f.sun.xyz)/1600.,1);
}
vertex float4 lightVertex(uint i [[vertex_id]],uint k [[instance_id]],device const Vertex *v [[buffer(0)]],
                          device const Instance *instances [[buffer(1)]],constant Frame &f [[buffer(2)]]){
    Vertex a=v[i]; Instance inst=instances[k]; localPose(a,inst,f);
    return float4(sunCoord(worldPoint(a,inst,f),f),1);
}
// The steering column is close to the driver's eyes, especially when
// looking sideways. Use the same reverse-Z scale for reconstruction.
float nearPlane(constant Frame &f){
    if(f.pose.y>0.)return f.pose.y;
    if(f.driveInfo.x<1.5)return .5;
    if(f.driveInfo.z>0.)return .08;
    // Keep nearby poles behind the camera when orbiting at the kerb.
    float back=distance(f.eye.xz,f.driver.xz);
    return back>8.5?.5:clamp(back-3.1,.5,3.7);
}
// Where a piece of the driver's cabin stood one frame ago.
float3 trimBefore(float3 p,constant Frame &f){
    float3 q=transform(p-f.driver.xyz,-f.driver.w);
    q.yz=spin(q.yz,-f.controls.z);
    q.xy=spin(q.xy,f.pose.x-f.wasForward.w);
    q.yz=spin(q.yz,f.wasEye.w);
    return transform(q,f.wasDriver.w)+f.wasDriver.xyz;
}
// Movement across the picture since the last frame, as a share of its size.
float2 travelled(float2 at,float3 before,constant Frame &f){
    float3 d=before-f.wasEye.xyz;
    float z=dot(d,f.wasForward.xyz);
    if(z<.01)return float2(4.);
    float2 ndc=float2(dot(d,f.wasRight.xyz),-dot(d,f.wasUp.xyz)/f.wasUp.w)/(f.wasRight.w*z);
    return (at-f.viewport.zw)/f.viewport.xy-(.5+.5*ndc);
}
vertex Interpolants mainVertex(uint i [[vertex_id]],uint k [[instance_id]],device const Vertex *verts [[buffer(0)]],
                               device const Instance *instances [[buffer(1)]],constant Frame &f [[buffer(2)]]){
    Vertex a=verts[i];Instance inst=instances[k];
    bool trim=inst.pos.w>=0.&&a.uv.z==-50.;
    localPose(a,inst,f);
    float3 p=worldPoint(a,inst,f);
    if(a.uv.z<=-101.){
        float4 car=f.cars[int(-101.-a.uv.z)];
        a.n.xz=a.n.xz*car.z+float2(-a.n.z,a.n.x)*car.w;
    }
    float3 d=p-f.eye.xyz;
    float z=dot(d,f.forward.xyz);
    float2 screen=float2(dot(d,f.right.xyz),dot(d,f.up.xyz)/f.up.w)/f.right.w;
    screen+=z*float2(2,-2)*f.viewport.zw/f.viewport.xy;
    Interpolants o;
    o.pos=float4(screen,nearPlane(f),z);
    o.world=p;o.before=trim?trimBefore(p,f):p;o.normal=float4(transform(a.n.xyz,inst.tint.x),a.n.w);
    o.albedo=float4(a.c.xyz*inst.tint.yzw,a.c.w);
    if(a.p.w==3. && a.n.w>=40. && a.uv.x<0.){
        // Carry the eye ray in vehicle space through the window. Live
        // instances and the scripted Riverside shot encode yaw differently.
        float3 ray=transform(d,-inst.tint.x);
        if(a.uv.z<=-101.){
            float2 cs=f.cars[int(-101.-a.uv.z)].zw;
            ray.xz=d.xz*cs.x+float2(d.z,-d.x)*cs.y;
        }else if(instances[k].pos.w<0.){
            ray.yz=spin(ray.yz,-instances[k].tint.w);
        }
        o.albedo.xyz=ray;
    }
    o.uv=a.uv.xy;o.kind=a.p.w;o.code=a.n.w;o.wall=a.c;
    return o;
}
float lineAA(float x,float width,float pixel){
    float dx=abs(fract(x+.5)-.5);
    float fine=1.-smoothstep(width-pixel*.45,width+pixel*.45,dx);
    return mix(fine,min(1.,2.*width),smoothstep(.28,.9,pixel));
}
float3 pavement(float2 q,float2 pixel,float3 base){
    // Sandstone flags with staggered joints, bevels and exposed aggregate.
    float2 tile=q/float2(.61,.409),fw=pixel/float2(.61,.409);
    tile.x+=floor(tile.y)*.5;
    float grout=max(lineAA(tile.x,.005,fw.x),lineAA(tile.y,.007,fw.y));
    float lip=max(lineAA(tile.x-.009,.005,fw.x),lineAA(tile.y-.012,.006,fw.y));
    float stain=.15*noise(q*.77)+.08*noise(q*3.)+.25*noise(q*69.);
    float tone=hash21(floor(tile));
    return base*(.66+stain+.18*tone-.61*grout+.18*lip);
}
float3 masonry(float2 uv,float2 pixel,float3 base){
    float2 size=float2(.243,.086);
    float2 b=uv/size;
    b.x+=.5*floor(b.y);
    float joint=max(lineAA(b.x,.019,pixel.x/size.x),lineAA(b.y,.054,pixel.y/size.y));
    float grain=.68+.39*hash21(floor(b))+.18*noise(uv*65.);
    return mix(base*grain,float3(.46,.397,.305),.59*joint);
}
// A continuous material across the mapped terrain and the modelled verge.
// Mix two differently scaled samples so bare spots don't repeat along a kerb.
float3 parkGrass(float2 p,thread float3 &n,texture2d<float> turf,texture2d<float> turfNormal){
    constexpr sampler lawn(coord::normalized,address::repeat,filter::linear,mip_filter::linear,max_anisotropy(4));
    float2 q=spin(p,-.37);
    float dry=.48*noise(q*.083)+.32*noise(p*.56)+.20*noise(q*1.9);
    float3 fine=turf.sample(lawn,q/2.51).rgb;
    float3 coarse=turf.sample(lawn,float2(-p.y,p.x)/8.36).rgb;
    float2 blade=turfNormal.sample(lawn,q/2.51).rg*2.-1.;
    n=unit(float3(0,1,0)+float3(spin(blade*float2(1.,-1.),.37),0.).xzy*.65);
    float3 fibres=mix(fine,coarse,.34);
    float moisture=1.-smoothstep(.36,.73,dry+.31*(fibres.r-fibres.g));
    float3 pigment=mix(float3(.192,.173,.061),float3(.087,.151,.039),moisture);
    float cut=sin(q.y*2.7+.5*noise(q*.4));
    return pigment*clamp(.17+fibres.g*6.5+fibres.r*.8,.32,2.1)*(1.+.031*cut);
}
// Pigmented bitumen, with pale aggregate breaking through the oxidised binder.
// Use the same mips for the narrow red shoulder and the wider shared path.
float3 redPath(float2 p,thread float3 &n,texture2d<float> stone,texture2d<float> bump,
               texture2d<float> seams,float3 base){
    constexpr sampler path(coord::normalized,address::repeat,filter::linear,mip_filter::linear,max_anisotropy(4));
    float2 st=spin(p,.43)/1.69;
    // Split the fine and broad detail between two independent orientations.
    float2 broad=spin(p,-.94)/3.97+.32;
    float gravel=.57*stone.sample(path,st).g+.43*stone.sample(path,broad).g;
    float2 slope=spin(bump.sample(path,st).rg*2.-1.,-.43);
    float binder=seams.sample(path,spin(p,.71)/18.).r;
    float fade=.47*noise(p*.23)+.33*noise(p*.87)+.20*noise(p*3.2);
    float3 oxide=mix(base,float3(.136,.081,.068),.82);
    float3 hue=mix(oxide,float3(.194,.123,.103),smoothstep(.37,.82,fade)*.69);
    float2 mottling=spin(bump.sample(path,broad).rg*2.-1.,.94);
    slope=mix(slope,mottling,.35);
    n=unit(float3(0,1,0)+float3(slope.x,0.,-slope.y)*.21);
    return hue*clamp(.28+gravel*4.33+binder*1.1+.41*fade,.38,1.81)+
           float3(.12,.11,.098)*smoothstep(.135,.31,gravel);
}
// The deferred pass has one surface per pixel. Look through the laminated
// glass into a shallow cabin volume before applying exterior reflections.
// Distances in this function are car-local metres, with +Z towards the boot.
float seatOcclusion(float3 p,float3 ray,float3 centre,float3 size){
    float3 d=ray/size, q=(p-centre)/size;
    q+=d*max(0.,-dot(q,d)/max(dot(d,d),1.e-6));
    return 1.-smoothstep(.76,1.17,dot(q,q));
}
float3 throughWindow(float3 p,float3 ray,float model){
    float high=abs(model-41.)<.5?.126:0.;
    float roof=1.34+high;
    // Test the sightline against the opposite window, roof and belt.
    float3 bound=select(float3(-.75,.85,-.80),float3(.75,roof,1.22),ray>0.);
    float3 exitDistance=(bound-p)*sign(ray)/max(abs(ray),.001);
    float3 farPane=p+ray*max(0.,min(exitDistance.x,exitDistance.z));
    float y=farPane.y-.06*max(farPane.z,0.);
    float opening=smoothstep(.83,.97,y)*(1.-smoothstep(roof-.085,roof+.008,y));
    opening*=.18+.82*smoothstep(.036,.066,abs(farPane.z-.25));
    float seat=0.;
    for(int i=0;i<2;i++){
        float side=i==0?-.385:.385;
        seat=max(seat,seatOcclusion(p,ray,float3(side,.857,.16),float3(.242,.233,.119)));
        seat=max(seat,seatOcclusion(p,ray,float3(side,1.136+high*.42,.166),float3(.156,.128,.092)));
        seat=max(seat,seatOcclusion(p,ray,float3(side,1.062+high*.42,.97),float3(.165,.132,.085)));
    }
    float sky=opening*(1.-.96*seat);
    float tint=mix(1.,.36,smoothstep(.22,.32,p.z));
    return float3(.006,.010,.015)+float3(.104,.144,.163)*sky*tint;
}
float shadeAt(float3 p,float3 N,constant Frame &f,depth2d<float> sm);
#include "street.metal"
fragment Surface materials(Interpolants in [[stage_in]],texture2d<float> map [[texture(0)]],texture2d<float> cover [[texture(1)]],
                           texture2d<float> aggregate [[texture(2)]],texture2d<float> relief [[texture(3)]],
                           texture2d<float> cracks [[texture(4)]],texture2d<float> turf [[texture(5)]],
                           texture2d<float> turfNormal [[texture(6)]],
                           texture2d_array<float> layerColour [[texture(7)]],texture2d_array<float> layerDetail [[texture(8)]],
                           texture2d<float> landCover [[texture(9)]],texture2d<float> noises [[texture(10)]],
                           texture2d<float> openMap [[texture(11)]],texture2d<float> levelMap [[texture(12)]],
                           texture2d<float> letters [[texture(13)]],depth2d<float> wideSun [[texture(14)]],
                           depth2d<float> closeSun [[texture(15)]],texture2d_array<float> foliage [[texture(18)]],
                           texture2d<float> bores [[texture(19)]],constant Frame &f [[buffer(2)]],
                           constant float4 *styles [[buffer(3)]],constant float *signalState [[buffer(4)]]){
    constexpr sampler asphalt(coord::normalized,address::repeat,filter::linear,mip_filter::linear,max_anisotropy(4));
    float3 N=unit(in.normal.xyz),p=in.world;
    float3 paint=in.albedo.rgb;
    float3 c=pow(max(paint,0.),float3(2.15));
    float2 uv=in.uv;
    float param=in.normal.w,aux=in.albedo.w;
    float night=f.forward.w;
    float glass=0.,emission=0.;
    int m=int(in.kind+.5);
    float2 pixel=max(float2(.0005),fwidth(uv));
    float footprint=max(.01,fwidth(p.x)+fwidth(p.z)+fwidth(p.y));
    float2 seed=p.xz+float2(.7,-.43)*p.y;
    if(m>=50){
        int data=whole(in.code);
        Skin s;
        if(m==50){
            float open=openness(p+N*1.2,N,f,openMap,levelMap);
            float sunHere=dot(N,f.sun.xyz)>0.?sunlight(p,N,f,wideSun,closeSun):0.;
            s=facade(p,N,uv,in.wall,in.code,f,styles,sunHere,open,layerColour,layerDetail,noises);
        }else if(m==52)s=earth(p,N,data,f,layerColour,layerDetail,noises,landCover);
        else if(m==53)s=kerb(p,N,uv,data,layerColour,layerDetail,noises);
        else if(m==54)s=marking(p,N,uv,in.code,paint,layerColour,layerDetail,noises);
        else if(m==56)s=lens(N,uv,data,signalState,f);
        else if(m==57)s=lettering(N,uv,in.code,paint,f,letters);
        else if(m==58)s=cabinGlass(N,float3(uv,aux),paint,in.wall,tubeAt(p,f,bores),f);
        else if(m==59)s=bulb(N,in.code,paint,tubeAt(p,f,bores).within,f);
        else if(m==55)s=leaves(p,in.normal.xyz,uv,data,in.albedo,in.wall,in.pos.xy,f,foliage);
        else if(m==63)s=barkSkin(p,N,uv,data,f,noises);
        else if(m==61){
            // Rubber, worn through where the tyre only brushed the road.
            float grain=noises.sample(tiled,p.xz*.83).r*.35+noises.sample(tiled,p.xz*5.7).g*.65;
            if(grain>in.code*(1.-smoothstep(.70,1.,abs(uv.x)))*1.2)pierce();
            s=plainSkin(paint,N,.66);
        }else if(m==62){s=plainSkin(float3(0.),N,1.);s.emit=paint*in.code;}
        else s=solid(p,N,uv,data,paint,f,layerColour,layerDetail,noises);
        if(m==51&&in.wall.x<-1500.)s=spinning(s,uv,in.wall.yzw);
        else if(m==51&&in.wall.x<-500.){
            // Daylight comes into a bus through its windows: little of it reaches the floor and the ceiling.
            float high=in.wall.y;
            s.ao*=mix(.26,.70,smoothstep(.45,1.50,high))*(1.-.40*smoothstep(1.95,2.44,high));
        }
        if(m==51&&data/32==15){
            // Daylight falls through an awning on those below.
            float3 e=unit(p-f.eye.xyz),up=N.y<0.?-N:N;
            if(dot(up,e)>0.)s.emit+=s.albedo*(irradiance(up,f)*openness(p+up,up,f,openMap,levelMap)*.7+
                                              sunWhite(f)*max(dot(up,f.sun.xyz),0.f)*sunlight(p+up*.03,up,f,wideSun,closeSun))*.42;
        }
        if(m==51&&data/32==16){
            // -aux holds the way the window faces, in 1024ths of a turn, and the distance behind it.
            m=Shown;
            float turn=floor(-aux/16.),a=turn*pi/512.;
            s.normal=float3(cos(a),0.,sin(a));s.ao=(-aux-16.*turn)/2.5;
        }else if(m!=55){
            // Thin sheets show the side that is looked at. Relief that would face away is hidden behind the relief
            // in front of it, so bend it back towards the eye.
            float3 e=unit(p-f.eye.xyz);
            if(fromBehind(p,N,e)){
                s.normal=-s.normal;
                if(m==51&&data/32==9){s.albedo=float3(.115,.115,.12);s.f0=.03;s.rough=.9;} // painted sheets are lined on the inside
            }
            float away=dot(s.normal,e)+.04;
            if(away>0.)s.normal=unit(s.normal-e*away);
        }
        Surface out=packSkin(s,m);
        out.motion=half2(travelled(in.pos.xy,in.before,f));
        return out;
    }
    if(m==1||m==2){
        float2 unitSize=float2(aux>.2?aux:(m==1?1.55:3.45),param>.5?param:3.45);
        float2 cell=uv/unitSize,fw=pixel/unitSize;
        float2 id=floor(cell);
        float2 local=fract(cell);
        float building=hash21(floor(paint.rg*125.)+floor(N.xz*10.));
        float pane=hash21(id+floor(building*137.));
        float suite=hash21(float2(floor(cell.x*.22),floor(cell.y))+building*53.);
        float level=hash21(float2(floor(cell.y),floor(building*140.)));
        float resolvable=1.-smoothstep(.18,1.,max(fw.x,fw.y));
        float strips=lineAA(cell.x,.018,fw.x);
        float lintel=lineAA(cell.y,.028,fw.y);
        float spandrel=lineAA(cell.y-.025,.09+.064*building,fw.y);
        float blinds=smoothstep(.1,.86,suite*.68+pane*.32);
        float3 glassTint=float3(.046,.087,.118);
        if(m==1){
            float3 panel=c*(.65+.7*level);
            float3 frame=mix(float3(.032,.041,.049),float3(.38,.4,.39),building*building);
            float3 interior=c*(.16+.31*blinds+.09*level)+float3(.011,.014,.015);
            interior+=float3(.10,.087,.061)*step(.71,pane)*step(.66,local.y)*resolvable;
            c=mix(interior,panel*.7,spandrel);
            c=mix(c,frame,max(strips,lintel));
            glass=(.48+resolvable*(pane-.5)*.19+.10*level)*(1.-.8*max(strips,lintel))*(1.-.45*spandrel);
        }else{
            float mullion=lineAA(cell.x-.5,.011,fw.x);
            float window=(1.-lineAA(cell.x,.168+.056*building,fw.x))*(1.-lineAA(cell.y-.045,.186,fw.y));
            c*=.77+.23*smoothstep(.14,.23,local.y);
            if(f.driveInfo.x>1. && building<.42 && footprint<.25){
                float3 brick=masonry(uv,pixel,c);
                c=mix(brick,c,smoothstep(.09,.25,footprint));
            }
            c=mix(c,glassTint*(.24+.8*blinds),window);
            c=mix(c,c*.4,mullion*window);
            glass=window*.48;
        }
        float inhabited=smoothstep(.60,.85,.59*suite+.23*pane+.18*level);
        float officeLight=.22+.78*smoothstep(.29,.41,local.y)*(1.-smoothstep(.81,.91,local.y));
        inhabited*=mix(.66,officeLight,resolvable);
        emission=glass*inhabited*(.015+1.28*night*night)*mix(.35,1.62,pane);
        if(f.driveInfo.x>0.) emission+=.44*glass*inhabited*step(.58,suite)*pane;
        if(f.live.x>.5)emission*=.04+.96*saturate(f.bounce.w*1.6); // room lights hardly show against the sun outside
        N=unit(N+float3(pane-.5,level-.5,suite-.5)*.012*resolvable);
    }else if(m==3){
        if(param>=40. && uv.x<0.){
            bool rearPane=param>42.5;
            c=throughWindow(float3(uv.x+2.,uv.y,aux),unit(paint),rearPane?param-3.:param);
            glass=.29-.087*smoothstep(.22,.32,aux);
            if(rearPane){
                float y=aux*12.;
                float wire=lineAA(y,.016,max(fwidth(y),.001));
                glass*=1.-.36*wire;
                c=mix(c,float3(.058,.029,.014),wire*.64);
            }
        }else{glass=.7;c*=.25;}
    }
    else if(m==4){
        float2 q=p.xz;
        float stain=noise(q*.12)*.16+noise(q*1.17)*.12;
        c*=.72+stain+.17*noise(q*.03);
        c*=1.-.11*lineAA(q.x*.5,.02,footprint*.31);
        c*=1.-.09*lineAA(q.y*.25,.01,footprint*.2);
    }else if(m==5){
        constexpr sampler groundSampler(coord::normalized,address::clamp_to_edge,filter::linear,mip_filter::linear,max_anisotropy(4));
        c*=map.sample(groundSampler,uv).xyz;
        float2 district=(p.xz+float2(2400.,2600.))/4800.;
        if(f.driveInfo.x>1. && all(district>=0.) && all(district<1.)){
            constexpr sampler pointSample(coord::normalized,address::clamp_to_edge,filter::nearest);
            int tag=int(cover.sample(pointSample,district).x*255.+.5);
            float grit=noise(p.xz*62.)-.5, patches=noise(p.xz*.68);
            float2 q=float2(dot(p.xz,float2(.93,.368)),dot(p.xz,float2(-.368,.93)));
            float3 surface;
            if(tag==2 || tag==3 || tag==9){
                surface=parkGrass(p.xz,N,turf,turfNormal);
                if(f.live.x>.5)surface=mix(float3(dot(surface,float3(.33))),surface,.80)*float3(.72,.57,.85);
                if(tag==3)surface*=.52;
                if(tag==9)surface=mix(surface,c,.56);
            }else if(tag==6){
                surface=redPath(p.xz,N,aggregate,relief,cracks,float3(.245,.058,.032));
                if(f.live.x>.5)surface=mix(float3(dot(surface,float3(.3,.6,.1))),surface,.62);
            }else if(tag==4||tag==8){
                surface=float3(.073,.075,.079)*(.83+.48*grit+.34*patches);
            }else if(tag==7){
                surface=float3(.288,.201,.129)*(.62+.63*patches+.35*grit+.12*noise(q*4.));
            }else{
                float3 stone=tag==5?float3(.37,.334,.262):float3(.242,.227,.196);
                if(tag==10)stone*=.61;
                surface=pavement(q,float2(footprint*.42),stone);
            }
            c=mix(surface,c,smoothstep(80.,230.,distance(f.eye.xz,p.xz)));
        }else if(f.driveInfo.x>0. && p.x>286. && p.x<908. && p.y<3.2) {
            float verge=p.z-.39*p.x+273.;
            if(verge>5. && verge<30.) {
                float turf=.5*noise(p.xz*56.)+.36*noise(p.xz*6.)+.14*noise(p.xz*.37);
                c=mix(c,float3(.082,.105,.038)*(.38+1.24*turf),smoothstep(6.,9.,verge)*(1.-smoothstep(19.,26.,verge)));
            }
        }
        c*=.89+.15*noise(p.xz*.22)+.11*noise(p.xz*2.1);
    }else if(m==6){
        float detail=noise(seed*2.4)*.65+noise(seed*6.)*.35;
        if(f.driveInfo.x>0. && param>.1){
            float lace=noise(seed*11.7)*.37+noise((p.xy+p.z*float2(.47,.18))*23.9)*.22+.41*detail;
            float cutoff=param>1.2?.55:(param>.98?.30:.465);
            if(lace<cutoff)pierce();
            c*=.56+1.15*lace;
            c+=float3(.02,.013,.003)*saturate(dot(unit(p-f.eye.xyz),f.sun.xyz));
        }else if(param>.1&&footprint<.55){
            if(param>1.2&&detail<.41)pierce();
            if(detail<.36&&abs(dot(N,unit(p-f.eye.xyz)))<.75)pierce();
        }
        c*=mix(.47,1.48,detail)*(.82+.36*noise(seed*.61));
        if(f.live.x>.5)c=mix(float3(dot(c,float3(.3,.6,.1))),c,.80)*float3(1.02,.80,.92); // olive, like the street trees
        N=unit(N+float3(detail-.5,.16,noise(seed*1.6)-.5)*.86);
    }else if(m==42){
        // The driver, traffic and all heads share the CPU signal plan.
        // Signed lens codes group each green/amber/red triplet by approach.
        int code=int(abs(param)+.5)-1;
        float phase=f.signals[clamp(code/3,0,2)]*sign(param);
        int live=phase==1.?0:phase==2.?1:2;
        float facing=smoothstep(.32,.77,dot(N,unit(f.eye.xyz-p)));
        float on=live==code%3?facing:0.;
        c=mix(.009+c*.042,c,on);
        emission=on*(live==0?5.5:4.8);
        m=14;
    }else if(m==7||m==14){
        emission=param*(m==7?.015+night:1.);
    }else if(m==8){
        c*=.84+.18*noise(p.xz*.38)+.16*noise(p.xz*3.);
    }else if(m==9){glass=.39;c*=.56;}
    else if(m==10){
        c*=.87+.15*noise(p.xz*2.);
        c*=1.-.18*lineAA(seed.x*3.1,.075,footprint*2.);
    }else if(m==11){
        c*=.63+.33*noise(p.xz*.08)+.31*noise(p.xz*.7)+.12*noise(p.xz*3.);
    }else if(m==13){
        glass=f.driveInfo.x>1.?.34:.21;
    }
    else if(m==0){
        c*=.94+.12*noise(seed*.72);
        // arch_bridge in landmarks/build.py maps the second UV coordinate
        // across the 5.24 m deck. The rail strips wash the planks from both sides.
        if(f.driveInfo.x>1. && N.y>.98 && p.x>27. && p.x<123. && p.z< -40. && p.z> -118.
           && abs(paint.r-.63)<.001 && abs(paint.g-.53)<.001){
            float edge=abs(uv.y-2.62);
            float plank=uv.x*6.;
            float seam=lineAA(plank,.027,pixel.x*6.);
            c*=(.72+.43*noise(float2(plank*4.,uv.y*.8)))*(1.-.66*seam);
            float wood=.54+.56*noise(float2(uv.x*49.,uv.y*2.))+.22*noise(p.xz*.83);
            emission=night*wood*(.025+.54*exp(-2.75*abs(2.44-edge)))*(1.-.86*seam);
        }
    }
    else if(m==15 && f.driveInfo.x>1.){
        // Two physical scales. Individual stones disappear into wheel wear
        // and the broad repaired seams as the view approaches the horizon.
        float2 tile=p.xz/2.05;
        float chip=aggregate.sample(asphalt,tile).g;
        float2 slope=relief.sample(asphalt,tile).rg*2.-1.;
        float repair=cracks.sample(asphalt,p.xz/30.+.13).g;
        float grain=noise(p.xz*82.)-.5;
        float grit=clamp((chip-.071)*6.3+.51*grain,-.34,.54);
        float edge=uv.x>0.?param:3.95;
        float x=abs(uv.x+(uv.x< -4.95?9.9:0.));
        float inset=edge-x;
        float weather=noise(uv*float2(2.7,.07));
        float track=1.-smoothstep(.08,.43,abs(abs(x-1.75)-.79));
        float patch=.43*noise(p.xz*.48)+.34*noise(p.xz*.13)+.23*weather;
        float join=1.-smoothstep(.008,.027+pixel.x,abs(x-.11-.035*noise(p.xz*.57)));
        c*=max(.23,.40+1.87*repair+grit+.41*patch+.17*weather-.14*track-.15*join);
        float line=(1.-smoothstep(.038,.065+pixel.x,x))*lineAA(uv.y/12.,.125,pixel.y/12.);
        if(p.x<(uv.x> -4.?384.:338.))line=0.;
        // The parking edge appears only where the carriageway fans out.
        float parking=smoothstep(5.1,6.4,edge)*(1.-smoothstep(.033,.057+pixel.x,abs(x-3.98)));
        if(p.x>=394.)line=max(line,parking*lineAA(uv.y/2.,.19,pixel.y/2.));
        float mark=line*saturate(.64+.24*noise(p.xz*27.)+.64*grit);
        c=mix(c,float3(.57,.56,.51),mark);
        float gutter=1.-smoothstep(.07,.28,inset);
        c*=1.-.46*gutter;
        float damp=.12+.52*smoothstep(.32,.77,patch)+.13*track+.14*gutter;
        glass=saturate(damp*(.97+grit))*(1.-.72*mark);
        N=unit(float3(.235*slope.x,1.,-.235*slope.y));
    }else if(m==27){
        c=parkGrass(p.xz,N,turf,turfNormal);
        if(f.live.x>.5)c=mix(float3(dot(c,float3(.33))),c,.80)*float3(.72,.57,.85);
    }else if(m==38){
        c=redPath(p.xz,N,aggregate,relief,cracks,c);
        if(f.live.x>.5)c=mix(float3(dot(c,float3(.3,.6,.1))),c,.62);
    }else if(m==39){
        // Exposed flecks of quartz and mica in the station's polished stone.
        float fleck=noise(seed*127.);
        float vein=noise(seed*8.);
        float close=1.-smoothstep(.01,.066,footprint);
        c*=.85+.3*vein+close*(fleck-.5)*1.26;
        c+=close*smoothstep(.77,.98,fleck)*.157;
        glass=.105+.14*close*smoothstep(.66,.88,fleck);
    }else if(m==40){
        // The pale folds on the upper part of the Perth Station sculpture.
        float ripple=sin(129.*noise(seed*1.3)+p.y*103.);
        float detail=1.-smoothstep(.013,.085,footprint);
        c*=.85+.14*detail*ripple;
        emission=(.06+.46*night)*(.68+.32*ripple*detail);
        c*=float3(1.,.886,.677);
    }else if(m==26){
        float2 tile=p.xz/4.6;
        float2 slope=relief.sample(asphalt,tile).rg*2.-1.;
        float coarse=noise(p.xz*.64);
        float grit=noise(p.xz*31.);
        c*=.44+.76*grit+.39*coarse;
        N=unit(N+float3(slope.x,0.,-slope.y)*.94);
    }else if(m==28||m==30){
        if(dot(N,p-f.eye.xyz)>0.)N=-N;
        float facing=pow(saturate(dot(unit(p-f.eye.xyz),f.sun.xyz)),6.);
        c*=.82+.34*noise(seed*6.);
        if(m==30){
            float rib=1.-smoothstep(.01,.055+pixel.x,abs(uv.x-.5));
            c*=.94+.19*rib+.12*uv.y;
        }
        c+=c*float3(1.45,.93,.29)*facing*f.sun.w;
    }else if(m==29){
        float2 bark=uv*float2(param>.5?15.:12.,param>.5?6.6:11.);
        float ring=lineAA(bark.y+.15*noise(bark),.097,pixel.y*9.);
        float scar=hash21(floor(bark+float2(.5*floor(bark.y),0.)));
        c*=.55+.64*noise(seed*39.)+.31*scar-.24*ring;
    }else if(m==32){
        // Hotel glazing. Room divisions stay fixed in metres as the view
        // moves. Adjacent panes bow slightly differently in their frames.
        float2 pitch=max(float2(param,aux),float2(.25));
        float2 q=uv/pitch,fw=pixel/pitch,bay=fract(q);
        float2 id=floor(q)+floor(31.*N.xz);
        float room=hash21(id),shade=hash21(id+29.);
        float frame=max(lineAA(q.x,.025/pitch.x,fw.x),lineAA(q.y,.036/pitch.y,fw.y));
        float drape=1.-smoothstep(.5*shade,.5*shade+.04+fw.x,min(bay.x,1.-bay.x));
        float pleats=.5+.5*sin(uv.x*42.);
        float lamp=smoothstep(.58,.77,room)*(1.-frame);
        float soffit=smoothstep(.74,.93,bay.y)*(1.-smoothstep(.93,.98,bay.y));
        float detail=1.-smoothstep(.05,.7,max(fw.x,fw.y));
        // Pale curtains on the hotel floors catch the evening light. Keep
        // the adjacent smoked glass and the apartments much more reflective.
        float sheer=smoothstep(.51,.73,paint.g);
        c*=.52+.32*room+.37*detail*drape*(.68+.32*pleats)+.32*sheer;
        c=mix(c,float3(.075,.076,.075),frame);
        glass=(.82-.24*drape*detail-.22*sheer)*(1.-.79*frame);
        emission=lamp*(.026+.63*night*night)*(.25+.21*shade+detail*(.53*soffit+.22*drape*pleats));
        float2 bow=(bay-.5)*(.009+.019*room)*detail;
        N=unit(N+float3(N.z*bow.x,bow.y,-N.x*bow.x));
    }else if(m==36){
        // Veined Kimberley sandstone. Displace the grain in each individual
        // slab, with staggered bedding joints and an occasional iron stain.
        float2 q=uv/float2(1.18,.49),fw=pixel/float2(1.18,.49);
        q.x+=.5*floor(q.y);
        float2 slab=floor(q);
        float seedTone=hash21(slab);
        float2 cut=(fract(q)+seedTone*17.)*float2(3.6,5.7);
        float mineral=noise(cut+noise(cut*.64)*1.8);
        float vein=smoothstep(.63,.86,mineral)*smoothstep(.32,.78,seedTone);
        float joint=max(lineAA(q.x,.004,fw.x),lineAA(q.y,.012,fw.y));
        float detail=1.-smoothstep(.17,.96,max(fw.x,fw.y));
        float fleck=noise(uv*87.)-.5;
        c*=1.+detail*(.18*(seedTone-.5)+.15*fleck+.15*(mineral-.5)-.64*joint);
        c*=mix(float3(1.),float3(.65,.52,.45),vein*detail*.71);
        emission=(.013+.035*night)*smoothstep(2.,7.,p.y)*(1.-smoothstep(10.,22.,p.y))*(1.-joint);
    }else if(m==37){
        // Alternating folds of the silver screen on The Towers and the
        // textured metal relief halfway along the hotel frontage.
        float2 cell=uv/float2(.49,.255);
        float2 fw=pixel/float2(.49,.255);
        float tilt=noise(cell*.164)*2.-1.;
        float glint=hash21(floor(cell));
        float seam=max(lineAA(cell.x,.025,fw.x),lineAA(cell.y,.06,fw.y));
        float amount=1.-smoothstep(.27,1.4,max(fw.x,fw.y));
        c*=(.9+.33*tilt+.39*(glint-.5)*amount)*(1.-.83*seam);
        glass=.41*(1.-seam);
        N=unit(N+float3(N.z*.23*tilt,(glint-.5)*amount*.71+.31*tilt,-N.x*.23*tilt));
    }else if(m==33||m==35){
        // Balcony edge panels and the green laminated glass of Swan Bells.
        glass=m==35?.63:.77;
        c*=m==35?.79:.47;
        c*=.93+.15*noise(seed*1.2);
    }else if(m==34){
        // Staggered basalt pavers in the jetty's shared street. Antialias
        // the recessed joints as the individual blocks approach pixel size.
        float2 scale=float2(.32,.162);
        float2 tile=uv/scale,fw=pixel/scale;
        tile.x+=.5*floor(tile.y);
        float seam=max(lineAA(tile.x,.008,fw.x),lineAA(tile.y,.016,fw.y));
        float lip=max(lineAA(tile.x-.016,.008,fw.x),lineAA(tile.y-.032,.014,fw.y));
        float fade=1.-smoothstep(.2,1.,max(fw.x,fw.y));
        float stone=mix(.5,hash21(floor(tile)),fade);
        float fleck=noise(p.xz*78.)-.5;
        float damp=noise(p.xz*.42);
        c*=.78+.36*stone+.36*fleck+.16*damp-.50*seam+.19*lip;
        glass=(.16+.29*damp+.13*stone)*(1.-.75*seam);
        N=unit(N+float3(.096*fleck,0.,.064*fade*(stone-.5)));
    }else if(m==31){
        float grit=aggregate.sample(asphalt,p.xz/2.05).g;
        c*=.32+3.7*grit+.52*noise(p.xz*53.);
        glass=.115;
    }else if(m==15){
        // Aggregate, wheel tracks, broken lane line and solid fog lines.
        float x=abs(uv.x+(uv.x< -5.?9.9:0.));
        float micro=noise(p.xz*111.)-.5;
        float grit=.7*micro+.46*(noise(p.xz*43.)-.5);
        float wear=noise(uv*float2(3.,.063));
        float tracks=smoothstep(.09,.38,abs(abs(x-1.75)-.78));
        float patch=noise(p.xz*.56)*.48+.26*noise(uv*.15)+.26*wear;
        float edge=1.-smoothstep(.037,.08+pixel.x,abs(x-3.54));
        float line=(1.-smoothstep(.036,.07+pixel.x,x))*lineAA(uv.y/12.,.125,pixel.y/12.);
        float mark=max(edge,line)*(.54+.35*noise(p.xz*21.));
        c*=.45+.22*tracks+.42*patch+.14*wear+grit;
        c=mix(c,float3(.61,.60,.52),mark);
        c*=1.-.57*smoothstep(3.67,3.97,x);
        glass=(.16+.59*smoothstep(.28,.73,patch)+.13*(1.-tracks))*(1.-.89*mark);
        glass*=.85+grit;
    }else if(m==16){
        c*=(.62+.42*noise(p.xz*2.)+.31*noise(p.xz*49.))*(1.-.66*lineAA(uv.y*.55,.004,pixel.y*.55));
    }
    else if(m==17){
        // Tyres follow lane centres independently of the surveyed kerbs.
        float lane=max(abs(aux),2.5);
        float x=abs(fract(uv.x/lane+(aux<0.?.5:0.))-.5)*lane;
        float track=1.-smoothstep(.11,.39,abs(x-.78));
        float wear=noise(uv*float2(3.,.063));
        float grit=.66*(noise(p.xz*104.)-.5)+.39*(noise(p.xz*39.)-.5);
        float patch=noise(p.xz*.47)*.47+.31*noise(p.xz*.136)+.22*wear;
        c*=.51-.17*track+.67*patch+.10*wear+grit;
        float inset=param-abs(uv.x);
        // Dark wet seam, precast gutter and occasional slotted drain.
        float close=1.-smoothstep(.035,.14,pixel.x);
        float gutter=close*(1.-smoothstep(.245,.27,inset))*smoothstep(0.,.06,inset);
        float joint=lineAA(uv.y/2.4,.003,pixel.y/2.4);
        float grate=1.-smoothstep(.33,.355,abs(fract(uv.y/28.+.21)-.5)*28.);
        float slot=lineAA(uv.y/.067,.28,pixel.y/.067);
        c=mix(c,float3(.30,.293,.272)*(.77+.43*patch+.46*grit-.4*joint),gutter);
        c*=1.-gutter*grate*(.29+.57*slot);
        c*=.58+.42*smoothstep(.03,.40,inset);
        glass=(.16+.53*smoothstep(.26,.77,patch)+.11*track)*(.89+grit);
        glass=mix(glass,.18+.42*grate,gutter);
    }else if(m==12 && f.driveInfo.x>1.){
        c*=.61+.33*noise(p.xz*23.)+.12*noise(p.xz*81.);
    }else if(m==23){
        c=pavement(uv,pixel,c);
    }else if(m==24){
        // Sight lines through a display window intersect a shallow display
        // shelf, then the back room. Keep the shop fit-out fixed as we pass.
        float3 d=unit(p-f.eye.xyz);
        float2 sight=float2(dot(d,float3(N.z,0.,-N.x)),d.y);
        float2 slope=sight/max(abs(dot(d,N)),.19);
        float shop=hash21(floor(paint.rb*63.)+floor(N.xz*11.)+floor(uv.x/8.46));
        float2 q=uv+(1.6+shop)*slope;
        float2 display=uv+.53*slope;
        float2 pane=uv/float2(1.41,2.42);
        float jamb=lineAA(pane.x,.014,pixel.x/1.41);
        float rail=lineAA(pane.y,.012,pixel.y/2.42);
        float safety=lineAA((uv.y-1.12)/5.,.004,pixel.y*.2);
        float shelf=lineAA(display.y/.42,.04,pixel.y/.42)*step(display.y,1.8);
        float downlight=length(float2((fract(q.x/2.82)-.5)*2.82,q.y-2.56));
        float light=(1.-smoothstep(.055,.13,downlight))+.19*exp(-3.*downlight);
        float room=hash21(floor(q*float2(1.2,.7)));
        float2 cell=display*float2(6.4,2.38);
        float stock=hash21(floor(cell)+floor(shop*37.));
        float goods=step(fract(cell.y),.26+.64*stock)*step(.1,fract(cell.x))*step(display.y,1.68);
        float window=step(.31,shop)*step(0.,display.y)*(1.-smoothstep(.06,.21,footprint));
        float shade=step(shop,.19)*step(1.74+shop*3.,uv.y);
        float frame=max(rail,jamb);
        float3 back=mix(float3(.12,.074,.035),float3(.043,.061,.072),shop)*(.37+.92*room);
        back=mix(back,mix(float3(.025,.039,.035),float3(.31,.129,.044),stock),window*goods);
        back*=1.-.69*window*shelf;
        back=mix(back,float3(.123,.112,.091)*(.69+.31*lineAA(uv.y/.069,.36,pixel.y/.069)),shade);
        c=mix(back,c*.63,frame)+.30*safety;
        glass=(.56+.16*room)*(1.-frame);
        float lit=.19+.81*step(.24,shop);
        emission=(.013+.041*room+.91*light+.045*window*stock*goods)*lit*(.53+2.26*night)*(1.-frame)*(1.-shade);
    }else if(m==25){
        c=masonry(uv,pixel,c);
    }else if(m==18||m==19||m==21){
        // Grain stays fixed in the hide as the car and steering wheel rotate.
        float3 local=transform(p-f.driver.xyz,-f.driver.w);
        local.yz=spin(local.yz,-f.controls.z);
        float3 face=transform(N,-f.driver.w);
        face.yz=spin(face.yz,-f.controls.z);
        // Blend the three projections in cabin space, including the sides
        // of the seat bolsters and the underside of the roof.
        float3 w=face*face;w*=w;w/=dot(w,float3(1.));
        float2 leatherUV=uv*float2(.1689,.0167);
        float3 tex=local*694.;
        float grain=m==21?noise(leatherUV*714.):
            dot(w,float3(noise(tex.yz),noise(tex.xz),noise(tex.xy)));
        c*=1.+(grain-.5)*(m==19?.09:(m==21?.54:.29));
        if(m==21 && abs(sin(uv.x))>.61){
            float2 hole=leatherUV*238.;
            hole.x+=.5*fmod(floor(hole.y),2.);
            c*=.48+.52*smoothstep(.115,.225,length(fract(hole)-.5));
        }
        glass=m==19?.31:.014;
    }else if(m==20)emission=param;
    else if(m==22){
        c=float3(uv,param); // 0 centre, 1 passenger side, 2 driver side
    }
    if(f.driveInfo.x>1. && (m==5||m==23||m==26||m==27) && distance(f.eye.xz,p.xz)<42.){
        // Ground contact follows the instance positions, including palms
        // in paved tree wells. Fade before the nearest set can change.
        float r2=1.;
        for(int j=0;j<int(f.instruments.w);++j){
            float2 dp=p.xz-f.roots[j].xz;
            r2=min(r2,dot(dp,dp)*f.roots[j].w);
        }
        float amount=(1.-smoothstep(21.,42.,distance(f.eye.xz,p.xz)))*(1.-smoothstep(.04,1.,r2));
        c*=1.-.68*amount;
        if(m==27)c=mix(c,float3(.052,.031,.018),amount*.55);
    }
    // The older models were painted for an amber sunset. In white daylight the same paint looks stronger than it is.
    if(f.live.x>.5&&m!=5&&m!=6&&m!=7&&m!=14&&m!=27&&m!=38&&(m<18||m>22))c=mix(float3(dot(c,float3(.3,.6,.1))),c,.78);
    Surface result;
    result.base=half4(half3(c),half(glass));
    result.normal=half4(half2(N.xy),half((N.z<0.?-1.:1.)*(m+1)),half(emission));
    result.extra=half4(0.h);
    result.motion=half2(travelled(in.pos.xy,in.before,f));
    return result;
}
constexpr sampler envSampler(coord::normalized,s_address::repeat,t_address::clamp_to_edge,filter::linear,mip_filter::linear);
float3 skyLight(float3 v,constant Frame &f,texture2d<half> sky,float blur,texture2d<float> table){
    if(f.live.x>.5)return skyRadiance(unit(float3(v.x,max(v.y,.004f),v.z)),f,table);
    float2 east=float2(f.sun.z,-f.sun.x);
    float a=atan2(dot(v.xz,east),dot(v.xz,f.sun.xz));
    float t=asin(clamp(v.y,0.,1.));
    float2 uv=float2(.5+a/(2.*pi),.9985-t*(2./pi)*.9985);
    float3 col=float3(sky.sample(envSampler,uv,level(blur)).rgb);
    // Inpaint the bright patch in the fixed HDR panorama as the solar disc moves away.
    // Sample cloud colours on either side at the same altitude to keep the horizon still.
    float offset=length(float2(a,t-.143)); // angular distance from the photographed sun
    if(f.sun.y<.152 && offset<.12){
        float replace=(1.-smoothstep(.055,.12,offset))*(1.-smoothstep(.135,.152,f.sun.y));
        float3 left=float3(sky.sample(envSampler,float2(.480,uv.y),level(blur)).rgb);
        float3 right=float3(sky.sample(envSampler,float2(.520,uv.y),level(blur)).rgb);
        col=mix(col,mix(left,right,smoothstep(-.125,.125,a)),replace);
    }
    float mu=saturate(dot(v,f.sun.xyz));
    float toward=pow(mu,7.);
    float horizon=exp(-t*4.6);
    float3 tint=mix(float3(.58,.76,.99),float3(1.39,.80,.44),saturate(.76*horizon+.74*toward));
    col*=tint;
    col+=float3(.115,.066,.044)*horizon+float3(.035,.056,.086)*(1.-horizon);
    // Compress the broad glow while preserving a hot, sub-degree solar core.
    float shoulder=1.+max(dot(col,float3(.23,.69,.08))-.50,0.)*.39;
    col=col/shoulder;
    col+=f.sun.w*(float3(2.8,1.34,.54)*pow(mu,960.)+float3(35,25,14)*smoothstep(.999977,.999993,mu));
    float3 dusk=float3(.005,.010,.028)+float3(.043,.027,.048)*horizon+float3(.072,.038,.025)*toward*horizon;
    return mix(col,dusk,f.forward.w);
}
float3 aerial(float3 c,float3 v,float dist,constant Frame &f,texture2d<float> table){
    if(f.live.x>.5){
        float3 T=exp(-dist*f.live.z*exp(-max(0.,f.eye.y+.5*dist*v.y)/900.)*float3(.62,.86,1.35));
        return c*T+skyRadiance(unit(float3(v.x,max(v.y,.035f),v.z)),f,table)*(1.-T);
    }
    float mu=saturate(dot(f.sun.xyz,v));
    float broad=pow(mu,5.);
    float sunHaze=pow(mu,34.);
    float3 haze=float3(.34,.351,.408)+float3(.59,.27,.102)*broad+float3(.72,.32,.102)*sunHaze;
    haze=mix(haze,float3(.015,.021,.048)+.022*broad,f.forward.w);
    float extinction=(.000133+.00015*broad)*exp(-.00085*max(0.,f.eye.y+.5*dist*v.y));
    if(f.driveInfo.x>0.)extinction*=2.25;
    float3 T=exp(-dist*extinction*float3(.88,1.,1.18));
    return mix(haze,c,T);
}
float shadeAt(float3 p,float3 N,constant Frame &f,depth2d<float> sm){
    constexpr sampler pc(coord::normalized,address::clamp_to_edge,filter::linear,compare_func::greater_equal);
    // In the live city the map widens with height, so the offsets follow the size of its texels.
    float texel=f.live.x>.5?2.*f.lightX.w/float(sm.get_width()):0.,nl=saturate(dot(N,f.sun.xyz));
    float lift=texel>0.?.03+texel*1.35*sqrt(1.-nl*nl):f.driveInfo.x>0.?.055:.24;
    float3 sc=sunCoord(p+N*lift,f);
    float2 uv=sc.xy*float2(.5,-.5)+.5;
    if(f.sun.w==0.)return 0.;
    if(any(abs(sc.xy)>.999))return .80*f.sun.w;
    float z=sc.z+(texel>0.?.05+texel*.4:f.driveInfo.x>0.?.085:.31)/26000.;
    float s=0.;
    float2 r=float2(.73,.39)/float(sm.get_width());
    s+=sm.sample_compare(pc,uv+r,z);s+=sm.sample_compare(pc,uv-r,z);
    r=float2(-r.y,r.x);
    s+=sm.sample_compare(pc,uv+r,z);s+=sm.sample_compare(pc,uv-r,z);
    return s*.25*f.sun.w;
}
float3 diffuse(float3 c,float3 n,float3 pos,float visibility,float occlusion,bool leaves,constant Frame &f){
    float skylight=saturate(.52+.48*n.y);
    float3 bounce=mix(float3(.122,.108,.108),float3(.308,.365,.474),skylight);
    float nl=dot(n,f.sun.xyz);
    float direct=leaves?.24+.63*abs(nl):max(nl,0.);
    if(f.live.x>.5)return c*(irradiance(n,f)*occlusion+f.bounce.rgb*(1.-occlusion)*.6+sunWhite(f)*direct*visibility*(.64+.36*occlusion));
    float3 sun=float3(3.76,1.89,.79)*direct*visibility;
    float3 nightLight=float3(.023,.036,.082)*(.5+skylight);
    return c*mix(bounce*occlusion+sun*(.64+.36*occlusion),nightLight*occlusion,f.forward.w);
}
float3 traceReflect(float3 p,float3 d,float3 environment,float rough,constant Frame &f,device const Vertex *mesh,
                    primitive_acceleration_structure city,depth2d<float> shadow,texture2d<float> table,constant float4 *styles,
                    texture2d<float> bores){
    ray r(p,d,.16,5500.);
    intersector<triangle_data> tracer;
    tracer.assume_geometry_type(geometry_type::triangle);
    tracer.force_opacity(forced_opacity::opaque);
    auto hit=tracer.intersect(r,city);
    if(hit.type==intersection_type::none)return environment;
    device const Vertex* tri=mesh+3*hit.primitive_id;
    float2 b=hit.triangle_barycentric_coord;
    float3 alb=tri[0].c.xyz*(1.-b.x-b.y)+tri[1].c.xyz*b.x+tri[2].c.xyz*b.y;
    float3 q=p+d*hit.distance;
    float3 n=tri[0].n.xyz;
    int kind=int(tri[0].p.w+.5);
    float3 c=alb*alb;
    if(kind==5)c=float3(.075,.088,.061);
    float3 lamp=float3(0.);
    if(kind>=50){
        int data=whole(tri[0].n.w);
        if(kind==50){
            // Windows as flat panes: enough for a reflection of a reflection.
            constant float4 *st=styles+8*(data%128);
            float2 uv=tri[0].uv.xy*(1.-b.x-b.y)+tri[1].uv.xy*b.x+tri[2].uv.xy*b.y;
            float row=(uv.y-tri[0].c.w)/max(tri[0].c.y,1.f);
            float2 cell=float2(fract(uv.x),fract(row));
            bool glass=abs(cell.x-.5)<st[0].z*.5&&cell.y>st[1].x&&cell.y<st[1].y&&(data/16384)%4<2;
            c=glass?st[5].rgb*.10:st[3].rgb*st[3].rgb*.62;
            if(glass){
                lamp=float3(1.,.72,.44)*step(hash21(float2(floor(uv.x),floor(row))+float(data%977)),f.bounce.w*st[6].w*1.6)*mix(.05,.026,f.live.x<.5?f.forward.w:f.beam.w);
                lamp+=skyRadiance(unit(float3(d.x,abs(d.y)+.05,d.z)),f,table)*st[4].w*.8;
            }
        }else if(kind==52)c=data%16==1?float3(.085,.082,.078):data%16==0?float3(.135,.130,.105):float3(.26,.235,.19);
        else if(kind==53)c=float3(.27,.255,.225);
        else if(kind==51&&data/32==5)lamp=c*mix(.3,1.2,f.live.x<.5?1.:f.beam.w);
        else if(kind==51&&data/32==10)lamp=c*1.3;
        else if(kind==51&&data/32==12)lamp=c*1.3*f.boreLight.y;
        else if(kind==51&&data/32==13)lamp=c*.26;
        else if(kind==51&&data/32==11)c*=.85;
        else if(kind==51&&data/32==16){lamp=c*mix(.19,.24,f.beam.w);c*=.1;}
        else if(kind==51&&data/32==14)c=c*.6+.02;
        else if(kind==51&&data/32==15)c=float3(.36,.36,.38);
        else if(kind==51&&data%32<28)c*=.55;
    }
    Tube tube=tubeAt(q-d*.04,f,bores);
    if(tube.within>0.){
        if(dot(n,d)>0.)n=-n;
        return c*(tubeLight(tube,n,f)+irradiance(n,f)*tubeSky(tube,n))+lamp;
    }
    float visibility=shadeAt(q,n,f,shadow);
    c=diffuse(c,n,q,visibility,.82,false,f);
    if(kind==1||kind==2||kind==3||kind==32){
        float2 uv=tri[0].uv.xy*(1.-b.x-b.y)+tri[1].uv.xy*b.x+tri[2].uv.xy*b.y;
        float pane=hash21(floor(uv/float2(1.6,3.65)));
        // The glass mirrors a share of the sky, which fades after sunset.
        const bool live=f.live.x>.5;
        c=c*(.36+.39*pane)+(live?irradiance(n,f)*.30:float3(.043,.06,.074)*(.8-.7*f.forward.w));
        c+=live?float3(1.,.71,.42)*smoothstep(.60,.80,pane)*f.bounce.w*mix(.07,.048,f.beam.w):float3(1.,.63,.28)*smoothstep(.78,.92,pane)*f.forward.w;
    }
    float3 air=aerial(c+lamp,d,hit.distance,f,table);
    return mix(air,environment,rough*.15);
}
// Analytic derivative of a smoothed random height lattice. Each frequency
// travels independently with gravity-wave dispersion and a different heading.
float2 slopeNoise(float2 p){
    float2 i=floor(p),x=fract(p);
    float2 u=x*x*x*(x*(x*6.-15.)+10.);
    float2 du=30.*x*x*(x-1.)*(x-1.);
    float a=hash21(i),b=hash21(i+float2(1,0));
    float c=hash21(i+float2(0,1)),d=hash21(i+1.);
    return du*float2(mix(b-a,d-c,u.y),mix(c-a,d-b,u.x));
}
// One low-discrepancy cosine-weighted visibility sample for each subexposure.
// Long occlusion rays preserve directional skylight around balconies and street canyons.
float ambientVisibility(float3 p,float3 n,uint2 xy,constant Frame &f,primitive_acceleration_structure city){
    float pass=f.settings.x;
    float a=fract(hash21(float2(xy%128))+.618033989*pass);
    float b=fract(hash21(float2(xy.yx%131)+37.)+.414213562*pass);
    float3 tangent=unit(cross(n,abs(n.y)<.96?float3(0,1,0):float3(1,0,0)));
    float3 dir=n*sqrt(1.-b)+sqrt(b)*(cos(a*2.*pi)*tangent+sin(a*2.*pi)*cross(n,tangent));
    ray probe(p+n*.065,dir,.05,52.);
    intersector<triangle_data> inter;
    inter.assume_geometry_type(geometry_type::triangle);
    inter.force_opacity(forced_opacity::opaque);
    auto h=inter.intersect(probe,city);
    return h.type==intersection_type::none?1.:.43+.57*smoothstep(0.,52.,h.distance);
}
float2 waveSlope(float2 p,float t,float footprint){
    float2 slope=0.;
    float2 axis=normalize(float2(.93,.35));
    float freq=.24;
    float gain=.011;
    for(int i=0;i<8;i++){
        float fade=1.-smoothstep(.35,1.7,freq*footprint);
        float2 across=float2(-axis.y,axis.x);
        float2 coord=float2(dot(p,axis),dot(p,across)*.48);
        float2 swirl=slopeNoise(coord*freq-float2(t*sqrt(1.56*freq),t*.07));
        slope+=(axis*swirl.x+across*swirl.y*.48)*gain*fade;
        axis=float2(.819*axis.x-.574*axis.y,.574*axis.x+.819*axis.y);
        gain=min(.037,gain*1.29);
        freq*=2.07;
    }
    return slope;
}
float boatWake(float2 p,constant Frame &f){
    float opacity=0.;
    for(int i=0;i<int(f.settings.y);i++){
        float4 w=f.wake[i*2];
        float t=f.driveInfo.x>1.?40.-abs(fmod(f.eye.w,80.)-40.):f.eye.w;
        float2 offset=p-(w.xy+t*w.zw);
        float2 course=normalize(w.zw);
        float along=-dot(offset,course);
        if(along<0.||along>210.)continue;
        float span=abs(dot(offset,float2(course.y,-course.x)));
        float width=f.wake[i*2+1].x;
        float lateral=span-along*.295-width*.41;
        float edge=exp(-abs(lateral)/(.37+along*.021));
        float inside=exp(-span/(width*.5+.041*along));
        opacity+=exp(-along*.019)*(edge*.80+inside*.84);
    }
    return saturate(opacity);
}
float3 river(float3 p,float3 d,float range,float footprint,constant Frame &f,texture2d<half> sky,depth2d<float> shadow,
             device const Vertex *mesh,primitive_acceleration_structure city,texture2d<float> table,constant float4 *styles,
             texture2d<float> bores){
    float wind=.46+.47*noise(p.xz*.014)+.29*noise(p.xz*.051);
    float2 slope=waveSlope(p.xz,f.eye.w,footprint)*wind;
    float foam=boatWake(p.xz,f);
    slope*=1.+1.9*foam;
    float3 n=unit(float3(slope.x,1.,slope.y));
    float3 r=reflect(d,n);r.y=abs(r.y);
    float cosV=saturate(-dot(n,d));
    float fresnel=.026+.94*pow5(1.-cosV);
    float3 env=skyLight(r,f,sky,2.8,table);
    float3 reflected=env;
    if(r.y<.82&&range<4400.&&f.settings.z<.5)
        reflected=traceReflect(p+float3(0,.04,0),r,env,.22,f,mesh,city,shadow,table,styles,bores);
    float sun=shadeAt(p,float3(0,1,0),f,shadow);
    float sheen=pow(saturate(dot(r,f.sun.xyz)),1850.);
    float3 depthColor=mix(float3(.008,.019,.028),float3(.019,.041,.052),wind*.62);
    depthColor*=.52+.48*sun;
    float3 col=mix(depthColor*(1.-.88*f.forward.w),reflected,fresnel);
    if(f.live.x>.5){
        // Tannin brown over the shallows, blue-green in the channel, lit by the hour.
        float3 body=mix(float3(.010,.030,.036),float3(.030,.040,.030),wind*.5);
        col=mix(body*(irradiance(float3(0.,1.,0.),f)*2.2+sunWhite(f)*sun*max(f.sun.y,0.f)),reflected,fresnel);
        col+=f.beam.rgb*sheen*sun*5.;
        col=mix(col,(irradiance(float3(0.,1.,0.),f)+sunWhite(f)*sun*max(f.sun.y,0.f))*.72,foam*(.48+.52*noise(p.xz*2.)));
        return aerial(col,d,range,f,table);
    }
    col+=float3(5.,3.05,1.4)*sheen*sun*(1.-f.forward.w);
    col=mix(col,float3(.69,.69,.6)*(.45+.55*sun)*(1.-.92*f.forward.w),foam*(.48+.52*noise(p.xz*2.)));
    return aerial(col,d,range,f,table);
}
float3 viewVector(float2 xy,constant Frame &f){
    float2 ndc=((xy+.5-f.viewport.zw)/f.viewport.xy)*float2(2.,-2.)+float2(-1.,1.);
    return f.forward.xyz+(f.right.xyz*ndc.x+f.up.xyz*ndc.y*f.up.w)*f.right.w;
}
float occlusion(uint2 xy,float3 p,float3 n,float dist,constant Frame &f,depth2d<float,access::read> depth){
    float radius=clamp(5.*f.viewport.x/(2.*dist*f.right.w),3.,94.);
    float2 dir=float2(.771,.637);
    float occ=0.;
    for(int i=0;i<12;i++){
        float r=1.5+radius*sq((float(i)+.45)/12.);
        float2 q=round(float2(xy)+dir*r);
        dir=float2(-.73737*dir.x-.67549*dir.y,.67549*dir.x-.73737*dir.y);
        if(any(q<0.)||any(q>=f.viewport.xy))continue;
        float z=depth.read(uint2(q));
        if(z<=0.)continue;
        float3 delta=f.eye.xyz+viewVector(q,f)*(nearPlane(f)/z)-p;
        float len=length(delta);
        occ+=saturate((dot(delta,n)-.023)/max(.02,len)-.05)*saturate(1.-len/10.);
    }
    return max(.31,1.-occ*.148);
}
kernel void illuminate(uint2 xy [[thread_position_in_grid]],constant Frame &f [[buffer(0)]],
            device const Vertex *mesh [[buffer(1)]],primitive_acceleration_structure city [[buffer(2)]],
            texture2d<half,access::read> albedo [[texture(0)]],texture2d<half,access::read> normals [[texture(1)]],
            depth2d<float,access::read> depth [[texture(2)]],depth2d<float> shadow [[texture(3)]],
            texture2d<half> sky [[texture(4)]],texture2d<half,access::read_write> hdr [[texture(5)]],texture2d<half> rear [[texture(6)]],
            texture2d<half> wingLeft [[texture(7)]],texture2d<half> wingRight [[texture(8)]],
            texture2d<half,access::read> extra [[texture(9)]],texture2d<float> table [[texture(10)]],
            texture2d<float> openMap [[texture(11)]],texture2d<float> levelMap [[texture(12)]],
            depth2d<float> closeSun [[texture(13)]],texture2d<float> noises [[texture(14)]],texture2d<float> lampMap [[texture(15)]],
            texture2d<float> bores [[texture(16)]],depth2d<float> portraits [[texture(17)]],constant float4 *styles [[buffer(3)]]){
    float3 v=viewVector(float2(xy),f);
    float3 d=unit(v);
    float distZ=nearPlane(f)/max(1.e-8f,depth.read(xy));
    float3 p=f.eye.xyz+v*distZ;
    float dist=distZ*length(v);
    float3 color;
    float road=0.;
    if(d.y<0.&&p.y<0.){
        dist=-f.eye.y/d.y;
        p=f.eye.xyz+d*dist;
        float footprint=2.*dist*f.right.w/f.viewport.x;
        color=river(p,d,dist,footprint,f,sky,shadow,mesh,city,table,styles,bores);
    }else if(distZ>50000.){
        color=f.live.x>.5?dome(d,f,table,noises):skyLight(d,f,sky,0.,table);
        if(f.live.x<.5)color=mix(aerial(float3(.12),d,16000.,f,table),color,smoothstep(-.006,.024,d.y));
    }else{
        float4 b=float4(albedo.read(xy)), encoded=float4(normals.read(xy));
        float3 n=float3(encoded.xy,sign(encoded.z)*sqrt(saturate(1.-dot(encoded.xy,encoded.xy))));
        int m=int(abs(encoded.z)+.5)-1;
        float sun=m>=50?0.:sunlight(p,n,f,shadow,closeSun);
        float ao=occlusion(xy,p,n,distZ,f,depth);
        float open=f.region.z>0.?openness(p+n*.5,n,f,openMap,levelMap):1.;
        Tube tube=tubeAt(p+n*.04,f,bores);
        const bool within=tube.within>0.;
        float daylit=1.;
        if(within){
            float3 up=n;
            if(dot(up,d)>0.)up=-up;
            daylit=open=tubeSky(tube,up);
        }
        if(m<50)ao*=mix(open,1.,f.live.x<.5?.6:0.);
        if(f.driveInfo.x<2.&&f.settings.z<.5&&dist<2400.&&m!=6&&m!=7&&m!=14)
            ao*=mix(ambientVisibility(p,n,xy,f,city),1.,smoothstep(1100.,2400.,dist));
        color=diffuse(b.xyz,n,p,sun,ao,m==6||m==28||m==30,f);
        if(within)color=b.xyz*(sunWhite(f)*max(dot(n,f.sun.xyz),0.f)*sun+(irradiance(n,f)*open+tubeLight(tube,n,f))*(ao/max(open,.02f)));
        float spec=b.w;
        if(m>=50){
            float4 x=float4(extra.read(xy));
            float rough=fract(x.w),own=floor(x.w)/15.;
            const bool leaf=m==55;
            // Bare skin and hair let some light through, so for them the shade begins a little inside.
            const bool flesh=m==Flesh,hair=m==Hair,shown=m==Shown;
            float nl=dot(n,f.sun.xyz);
            float vis=(leaf||nl>0.||((flesh||hair)&&nl>-.6))&&encoded.w>0.?sunlight(leaf&&rough>.88?p+f.sun.xyz*7.:flesh?p+f.sun.xyz*.012:hair?p+f.sun.xyz*.030:p,
                                                                                     leaf?f.sun.xyz*8.7:n,f,shadow,closeSun)*encoded.w:0.;
            // People close by cast fine shadows on themselves. The wider map then only has to know what stands around them.
            if((m==60||(m>=Flesh&&m<=Eye))&&nl>-.6&&encoded.w>0.){
                float2 own=portraitSun(hair?p+f.sun.xyz*.034:p,n,f,portraits);
                // A thin layer of hair above only dims the light.
                if(hair&&own.x>0.)own.x*=.6+.4*portraitSun(p+f.sun.xyz*.010,n,f,portraits).x;
                if(own.y>0.)vis=mix(vis,own.x*sunlight(p+f.sun.xyz*.30,n,f,shadow,closeSun)*encoded.w,own.y);
            }
            float3 f0=b.w<0.?b.rgb*(-b.w):float3(b.w),flat=b.w<0.?b.rgb*(1.+b.w):b.rgb;
            const float clear=m==58?b.x:0.;
            if(m==58)flat=float3(0.);
            if(!leaf&&!hair&&dot(n,d)>0.)n=-n;
            float3 r=reflect(d,n);
            float3 white=sunWhite(f)*pi;
            if(flesh)color=fleshLobe(f.sun.xyz,white*vis,n,-d,flat,f0,rough);
            else if(hair)color=hairLobe(f.sun.xyz,white*vis,n,x.xyz,-d,flat,rough);
            else color=beamLobe(f.sun.xyz,white*vis,n,-d,flat,f0,rough);
            if(m==60)color+=flat*white*vis*fuzz(f.sun.xyz,n,-d);
            if(leaf){
                // Sun through the leaf turns yellower, and glows most when looking towards it.
                float back=saturate(.35-.65*dot(n,f.sun.xyz)),glow=pow(saturate(dot(d,f.sun.xyz)),5.);
                float3 through=flat.b>flat.g?float3(.95,1.,1.12):float3(1.12,1.12,.52); // blossom keeps its own colour
                color+=flat*through*white*vis*(.10*back+.17*glow)*(.45+.55*own);
            }
            float shade=shown?1.:ao*own;
            // Light that has been in the skin comes out red, so folds and hollows in it never turn grey.
            float3 deep=flesh?float3(pow(shade,.80),shade,pow(shade,1.06)):float3(shade);
            if(m==60)deep*=1.+.55*pow4(1.-saturate(-dot(n,d)));
            if(within)color+=flat*((irradiance(n,f)+f.bounce.rgb)*open+tubeLight(tube,n,f))*deep;
            else color+=flat*(irradiance(n,f)*open+f.bounce.rgb*(1.-open)*(.65+.35*n.y))*deep;
            if(tube.porch>0.)color+=flat*tubeLight(tube,n,f)*tube.porch*deep;
            // Glossy surfaces mirror the street itself, rough ones a blurred sky and pavement.
            float3 soft=mix(irradiance(n,f),irradiance(r,f),.6);
            float3 env=r.y>-.02?mix(skyLight(r,f,sky,3.,table),soft,saturate(rough*2.2-.15)):soft;
            if(within)env=soft*tubeSky(tube,r)+tubeLight(tube,r,f)*.30; // the walls opposite
            if(rough<.24&&dist<1500.&&(f.settings.z<.5||dist<60.||f.live.x>.5))
                env=mix(traceReflect((shown?p-d*(own*2.5/max(-dot(n,d),.12f)):p)+n*.05,r,env,rough,f,mesh,city,shadow,table,styles,bores),env,
                        m==51?smoothstep(.075,.20,rough):0.); // dust near the road blurs what the paint mirrors
            else if(within)color+=tubeShine(tube,n,-d,f,f0,rough)*shade;
            float nv=saturate(-dot(n,d));
            if(hair)nv=max(nv,.55f); // strands round the edge of a head do not mirror the sky as a smooth ball would
            color+=env*envBRDF(f0,rough,nv)*mix(within?shade:shade*open,1.,rough<.24?.8:.35)*(hair?.24*shade*min(length(x.xyz),1.4f)*(1.-smoothstep(.42,.70,rough)):1.);
            float contact=dist<130.&&n.y>.4&&m!=51&&m!=55&&m!=58&&m<60?underCars(p,f):1.;
            color*=contact;
            color+=afterDark(p,n,d,flat,f0,rough,shade*contact,f,lampMap,noises,tube.within);
            if(!hair)color+=x.rgb; // hair keeps its direction there
            if(clear>0.){
                // Through the windows on the far side of a car shows the street behind it.
                float3 far=beyond(d,tube,f);
                if(dist<90.)far=traceReflect(p,d,far,.05,f,mesh,city,shadow,table,styles,bores);
                color+=far*clear;
            }
            encoded.w=0.;
        }else if(m==22){
            // The rear camera looks backwards. A mirror must reverse its image.
            constexpr sampler tap(coord::normalized,address::clamp_to_edge,filter::linear);
            float2 mirror=float2(1.-b.x,b.y);
            if(b.z<.5){
                mirror.y=.5+(mirror.y-.5)*.565;
                color=float3(rear.sample(tap,mirror,level(0.)).rgb);
            }else{
                // Slightly convex wing glass, with a wider field at its edges.
                float2 q=mirror-.5;
                mirror=.5+q*float2(.78,.92)*(.97+.22*dot(q,q));
                color=b.z<1.5?float3(wingLeft.sample(tap,mirror,level(0.)).rgb):
                              float3(wingRight.sample(tap,mirror,level(0.)).rgb);
            }
            color*=float3(.65,.77,.85)*(1.-.5*f.live.x*f.beam.w); // the glass dims itself after dark
        }else if(m==18||m==19||m==21){
            // Light through the glass above the bonnet. Sample the shadow
            // above the roof so the exterior shell cannot shade its own trim.
            float3 r=reflect(d,n);
            float vis=shadeAt(p+float3(0.,1.18,0.),float3(0.,1.,0.),f,shadow);
            float3 sunDir=f.sun.xyz;
            float direct=saturate(dot(n,sunDir));
            float rim=pow5(1.-saturate(abs(dot(n,d))));
            float sheen=pow(saturate(dot(r,sunDir)),m==19?140.:46.);
            float3 amber=float3(1.,.57,.235)*vis;
            float3 ambient=float3(.36,.42,.49)*(.58+.51*n.y)*(1.-.76*f.forward.w);
            float3 windshield=unit(float3(sin(f.driver.w),.37,-cos(f.driver.w)));
            float fill=saturate(dot(windshield,f.sun.xyz));
            float horizon=pow(saturate(dot(windshield,r)),4.);
            // A soft highlight from the sky, with a narrower low-sun glint.
            float3 windowLight=mix(float3(.55,.70,.96),float3(1.,.78,.54),fill);
            float bright=1.;
            if(f.live.x>.5){
                // The cabin sees a share of the real sky, or only the dials after dark.
                float3 dome_=irradiance(unit(n+float3(0.,.5,0.)),f)*daylit;
                if(within)dome_+=tubeLight(tube,unit(n+float3(0.,.6,0.)),f)*.8;
                ambient=dome_*(.34+.30*n.y)+float3(.010,.009,.008)*f.beam.w;
                amber=sunWhite(f)*vis*.42;
                windowLight=irradiance(float3(0.,1.,0.),f)*.62*daylit;
                if(within)windowLight+=tubeLight(tube,float3(0.,1.,0.),f)*.62;
                bright=1.-f.beam.w;
            }
            float3 daylight=windowLight*(.16+.84*(1.-f.forward.w))*mix(1.,bright,f.live.x);
            if(f.live.x<.5)amber+=float3(1.,.66,.29)*fill*(1.-f.forward.w)*.17;
            color=b.xyz*(ambient+amber*direct*2.35)*(.42+.58*ao);
            // Bounce off the dash onto the headliner and visors.
            color+=b.xyz*(f.live.x>.5?f.bounce.rgb*.5*daylit:float3(.236,.206,.169))*smoothstep(1.39,1.59,p.y-f.driver.y)*
                   (.24+.76*(1.-f.forward.w))*(.58+.42*ao);
            color+=daylight*(.055*horizon+.010*saturate(n.y))*(m==19?2.4:1.);
            // Broad, grazing window reflections on the curved leather bolsters.
            float leather=m==18?smoothstep(.08,.16,b.r-b.b):0.;
            float3 window=unit(float3(cos(f.driver.w),.51,sin(f.driver.w)));
            float sideWindow=pow(saturate(abs(dot(r,window))),9.);
            color+=leather*daylight*(.041*sideWindow+.061*rim+.023*horizon)*ao;
            color+=amber*(sheen*(m==19?2.2:.24)+rim*(.008+.44*direct));
            color+=amber*.091*pow(saturate(dot(r,sunDir)),17.)*saturate(n.y+.08);
            color+=skyLight(r,f,sky,6.,table)*daylit*spec*pow(saturate(.62+r.y),2.)*(.18+.55*rim)*ao;
        }else if(m==15||m==17||m==31||m==34){
            // Stretch running-light glints along the wet surface between the
            // viewer and each axle. Reject points behind the lights.
            float contact=1.;
            float3 glint=0.;
            float rough=noise(p.xz*27.);

            for(int i=0;i<int(f.driveInfo.y);++i){
                float4 car=f.cars[i];
                float2 delta=p.xz-car.xy;
                float2 q=abs(float2(dot(delta,car.zw),dot(delta,float2(-car.w,car.z))));
                float2 axis=float2(car.w,-car.z);
                float facing=dot(axis,car.xy-f.eye.xz);
                float2 lamp=car.xy-axis*2.37*sign(facing)-f.eye.xz;
                float along=dot(lamp,d.xz);
                float gap=along-dist;
                bool running=f.driveInfo.x<1.5 || i<int(f.instruments.z);
                if(running && gap>0. && gap<along*.65 && along<100.){
                    float lateral=abs(dot(lamp,float2(d.z,-d.x)));
                    float spread=.14+.033*gap;
                    float streak=exp(-sq((lateral-.71)/spread))*exp(-gap*.11)*saturate(1.-along*.01);
                    glint+=streak*(facing<0.?float3(.83,.92,1.15):float3(.87,.025,.005));
                }
                contact*=.16+.84*smoothstep(.0,.72,length(max(q-float2(.80,1.98),0.)));
            }
            if(f.driveInfo.x>1.){
                float2 axis=float2(sin(f.driver.w),-cos(f.driver.w));
                float2 dp=p.xz-f.driver.xz;
                float ahead=dot(dp,axis),across=abs(dot(dp,float2(axis.y,-axis.x)));
                float beam=smoothstep(1.,5.,ahead)*(1.-smoothstep(7.,38.,ahead));
                beam*=1.-smoothstep(.8+ahead*.09,1.7+ahead*.20,across);
                color+=float3(.035,.038,.042)*beam*(.14+f.forward.w);
            }
            if(f.live.x>.5){spec*=.10;glint*=f.beam.w;}
            color=(color+glint*spec*(.015+.34*rough*rough))*contact;
            if(m==15 && f.driveInfo.x>1.){
                float gloss=pow(saturate(dot(reflect(d,n),f.sun.xyz)),155.);
                color+=(f.live.x>.5?f.beam.rgb*.4:float3(3.7,1.86,.79))*gloss*spec*sun*contact;
            }
            road=spec*contact*ao;
        }else if(spec>.001){
            if(dot(n,d)>0.)n=-n;
            float3 r=reflect(d,n);
            float3 env=skyLight(r,f,sky,3.,table)*daylit;
            if(r.y<0.)env*=mix(.13,.87,exp(9.*r.y));
            float3 reflection=env;
            if(dist<3600.&&(f.settings.z<.5||(f.driveInfo.x>1.&&dist<20.))&&r.y<.9)
                reflection=traceReflect(p+n*.095,r,env,.08,f,mesh,city,shadow,table,styles,bores);
            float fresnel=pow5(1.-saturate(-dot(n,d)));
            float strength=mix(.31*spec,.68,fresnel);
            if(f.driveInfo.x>1. && (m==13||m==3)){
                // Bright clearcoat above the base paint, with dark lower panels.
                strength=mix(m==13?.12:min(.33,spec*.5),.82,fresnel);
                color*=float3(.85,.90,.95)*(.64+.36*saturate(.6+n.y));
                color+=sun*(f.live.x>.5?f.beam.rgb*.05:float3(.38,.27,.17))*pow(saturate(dot(r,f.sun.xyz)),95.);
            }
            color=color*(1.-strength)+reflection*strength*float3(.63,.83,1.)*(.61+.39*ao);
            color+=sun*spec*(f.live.x>.5?f.beam.rgb:float3(7.,4.5,2.1)*(1.-f.forward.w))*pow(saturate(dot(r,f.sun.xyz)),1100.);
        }
        if(m<50&&(m<18||m>22)&&f.live.x>.5)color+=afterDark(p,n,d,b.xyz,float3(.03),.7,ao,f,lampMap,noises,tube.within);
        if(f.live.x<.5&&f.driveInfo.x>1. && f.forward.w>.01 && dist<86. && (m<18||m>22)){
            for(int i=0;i<12;i++){
                float4 bulb=f.lamps[i];
                float3 ray=bulb.xyz-p;
                float r2=dot(ray,ray);
                if(r2>520.*bulb.w || ray.y<0.)continue;
                float3 l=unit(ray);
                float power=sq(1.-r2/(520.*bulb.w))*bulb.w*l.y*f.forward.w;
                float3 tint=bulb.w<.9?float3(1.,.52,.25):float3(1.,.76,.52);
                float edge=pow(saturate(dot(reflect(d,n),l)),m==13?95.:30.);
                color+=tint*power*((b.xyz+.045)*saturate(dot(n,l))*26./(18.+r2)+edge*spec*.73);
            }
        }
        if(f.driveInfo.x>1. && (m==3||m==9||m==35||m==41)){
            // The existing Quay arches and Bell Tower ribs after dusk.
            float night=f.forward.w;
            if(m==35)color+=b.xyz*.112*(1.-night*.95);
            if(m==41){
                // Warm uplights wash the copper sails from the pool edge.
                float wash=1.-smoothstep(6.,34.,p.y);
                color+=float3(.204,.012,.008)*night*wash*(.36+.64*abs(n.z));
            }else if(p.y>4. && distance(p.xz,float2(304.,-114.))<14.){
                float3 lamp=float3(.024,.063,.085);
                if(p.y>60.)lamp=float3(.79,.86,.91);
                else if(p.y>29.)lamp=float3(.003,.81,.109)*(m==9?1.:.119);
                else if(p.y<9.)lamp=float3(.011,.048,.26);
                else lamp*=.23+.73*smoothstep(16.,27.,p.y);
                color+=lamp*night*(m==9?.89:.53);
            }
            if(m==9 && p.y>5. && p.y<23. && distance(p.xz,float2(78.,-85.))<58.){
                float up=saturate((p.y-6.9)*.12);
                color+=float3(.207,.014,.39)*f.forward.w*(.07+.93*up)*(.31+.69*saturate(-n.y));
            }
        }
        if(m==12&&f.driveInfo.x>1.)color+=b.xyz*.16*f.forward.w;
        if(m==40||m==0)color+=float3(1.,.598,.24)*encoded.w;
        else if(m==7||m==14||m==20)color+=b.xyz*encoded.w;
        else color+=mix(float3(1.,.54,.25),float3(.69,.84,1.),noise(floor(p.xz*.022)+floor(p.y*.26)))*encoded.w;
        if(m==5||m==8){
            float light=noise(p.xz*.052);
            color+=float3(.15,.074,.026)*pow(light,5.)*f.forward.w;
        }
        // No haze between the eye and what it sees in the tunnel, or on the way out of it.
        float hazy=dist;
        if(within)hazy=f.boreLight.w>0.?0.:max(0.f,dist-min(tube.from,tube.to));
        else if(f.boreLight.w>0.)hazy=max(0.f,dist-f.boreLight.w);
        color=aerial(color,d,hazy,f,table);
        // Reserve negative reflectivity for foreground lens softness.
        if(m>=18&&m<=22)road=m==21?-1.:-.56;
    }
    if(f.live.x>.5)color=smokeOver(color,d,distZ>50000.&&!(d.y<0.&&p.y<0.)?1.e5f:dist,f);
    float sample=f.settings.x;
    float4 result=float4(color,road);
    if(sample>0.)result=mix(float4(hdr.read(xy)),result,1./(sample+1.));
    hdr.write(half4(clamp(result,float4(0.,0.,0.,-1.),float4(48.))),xy);
}
// Average the picture over the last frames. Each frame samples a different point inside its pixels,
// so edges, leaves and road paint settle to their true coverage. Old colours follow the motion of
// what they show, and are pulled back to the range seen around the pixel now.
float3 toSettle(float3 c,constant Frame &f){
    c/=1.+dot(c,float3(.25,.5,.25))*f.live.y;
    return float3(dot(c,float3(.25,.5,.25)),c.r-c.b,c.g-.5*(c.r+c.b));
}
float3 fromSettle(float3 y,constant Frame &f){
    float g=y.x+.5*y.z,mean=y.x-.5*y.z; // of red and blue
    float3 c=max(float3(mean+.5*y.y,g,mean-.5*y.y),float3(0.));
    return c/max(1.-dot(c,float3(.25,.5,.25))*f.live.y,.004f);
}
kernel void settle(uint2 xy [[thread_position_in_grid]],constant Frame &f [[buffer(0)]],
       texture2d<half,access::read> hdr [[texture(0)]],texture2d<half> past [[texture(1)]],
       texture2d<half,access::write> out [[texture(2)]],depth2d<float,access::read> depth [[texture(3)]],
       texture2d<half,access::read> motion [[texture(4)]]){
    constexpr sampler tap(coord::normalized,address::clamp_to_edge,filter::linear);
    float2 size=f.viewport.xy,uv=(float2(xy)+.5)/size;
    float4 now=float4(hdr.read(xy));
    float3 mean=0.,square=0.,lo=1.e4,hi=-1.e4,c=0.;
    float nearest=-1.;uint2 at=xy;
    for(int j=-1;j<=1;j++)for(int i=-1;i<=1;i++){
        uint2 q=uint2(clamp(float2(xy)+float2(float(i),float(j)),float2(0.),size-1.));
        float3 s=toSettle(float3(hdr.read(q).rgb),f);
        mean+=s;square+=s*s;
        if(i==0&&j==0)c=s;
        if(i==0||j==0){lo=min(lo,s);hi=max(hi,s);}
        float z=depth.read(q);
        if(z>nearest){nearest=z;at=q;}
    }
    mean/=9.;
    float3 spread=sqrt(max(square/9.-mean*mean,0.));
    // Sky and river are not in the motion picture: follow the view alone.
    float3 v=viewVector(float2(xy)+f.viewport.zw,f);
    float2 moved;
    bool water=v.y<0.&&(nearest<=0.||f.eye.y+v.y*nearPlane(f)/nearest<0.);
    if(water)moved=travelled((float2(xy)+.5+f.viewport.zw),f.eye.xyz-v*(f.eye.y/v.y),f);
    else if(nearest<=0.)moved=travelled((float2(xy)+.5+f.viewport.zw),f.eye.xyz+unit(v)*6.e4,f);
    else moved=float2(motion.read(at).xy);
    float2 was=uv-moved;
    if(f.pose.z<1.5||any(was<0.)||any(was>1.)){out.write(half4(now),xy);return;}
    // A sharp cubic filter in five taps keeps the past from blurring as it is carried along.
    float2 p=was*size,mid=floor(p-.5)+.5,t=p-mid;
    float2 w0=t*(-.5+t*(1.-.5*t)),w1=1.+t*t*(-2.5+1.5*t),w2=t*(.5+t*(2.-1.5*t)),w3=t*t*(-.5+.5*t),w12=w1+w2;
    float2 a=(mid-1.)/size,b=(mid+w2/w12)/size,d=(mid+2.)/size;
    float4 sum=float4(float3(past.sample(tap,b,level(0.)).rgb),1.)*(w12.x*w12.y);
    sum+=float4(float3(past.sample(tap,float2(b.x,a.y),level(0.)).rgb),1.)*(w12.x*w0.y);
    sum+=float4(float3(past.sample(tap,float2(a.x,b.y),level(0.)).rgb),1.)*(w0.x*w12.y);
    sum+=float4(float3(past.sample(tap,float2(d.x,b.y),level(0.)).rgb),1.)*(w3.x*w12.y);
    sum+=float4(float3(past.sample(tap,float2(b.x,d.y),level(0.)).rgb),1.)*(w12.x*w3.y);
    float3 old=toSettle(max(sum.rgb/sum.a,float3(0.)),f);
    float speed=length(moved*size);
    float room=mix(1.7,1.05,saturate(speed*.25));
    lo=max(lo-spread*.25,mean-spread*room);hi=min(hi+spread*.25,mean+spread*room);
    // Clip towards the middle of the box, which keeps the hue.
    float3 half_=max((hi-lo)*.5,float3(1.e-4)),off=old-(hi+lo)*.5,over=abs(off)/half_;
    float most=max(over.x,max(over.y,over.z));
    if(most>1.)old=(hi+lo)*.5+off/most;
    float fresh=max(1./f.pose.z,mix(.065,.13,saturate(speed*.12)));
    out.write(half4(half3(min(fromSettle(mix(old,c,fresh),f),float3(48.))),half(now.w)),xy);
}
// The brightness that the average of a picture settles at: a street by day, one after dark, or the tunnel.
float middle(constant Frame &f){return mix(mix(.20,.060,f.beam.w),.075,f.boreLight.z);}
kernel void highlights(uint2 xy [[thread_position_in_grid]],constant Frame& f [[buffer(0)]],
       texture2d<half,access::read> hdr [[texture(0)]],texture2d<half,access::write> glow [[texture(1)]]){
    float3 sum=0.;float meter=0.; // alpha carries the average brightness for the exposure
    for(uint i=0;i<4;i++)for(uint j=0;j<4;j++){
        float4 q=float4(hdr.read(min(4*xy+uint2(i,j),uint2(f.viewport.xy)-1)));
        float3 c=q.rgb;
        // Expose for the street: the dark cabin around the driver counts as neither bright nor dark.
        meter+=log2(q.w<-.01&&f.live.x>.5?middle(f)/f.live.y:dot(c,float3(.21,.72,.07))+1.e-4);
        sum+=max(c-(f.live.x>.5?1.1/f.live.y:.61),0.);
    }
    glow.write(half4(half3(sum/16.),half(meter/16.)),xy);
}
float3 filmic(float3 x){
    float3 a=x*(2.51*x+.03);
    float3 b=x*(2.43*x+.59)+.14;
    return saturate(a/b);
}
// Trace the eye ray through the raked windscreen or the nearest side
// window. Work in metres in the cabin frame so the glare and reflections
// stay on their panes when looking around. Trim is masked in the HDR pass.
float3 autoGlass(float3 c,float2 uv,float sunlit,float2 delta,constant Frame &f,texture2d<half> hdr){
    constexpr sampler tap(coord::normalized,address::clamp_to_edge,filter::linear);
    float k=f.live.x>.5?.42/f.live.y:1.; // the glass effects were set for the filmed exposure
    float3 dir=unit(viewVector(uv*f.viewport.xy-.5,f));
    float3 d=transform(dir,-f.driver.w);
    d.yz=spin(d.yz,-f.controls.z);
    constexpr float3 eye=float3(.308,1.27,.18);
    float side=d.x<0.?-1.:1.;
    float wall=(.98-.11*(eye.y-.96)-side*eye.x)/max(.01,side*d.x+.11*d.y);
    float plane=max(.01,-d.z+.49*d.y);
    float front=(eye.z+.733-.49*(eye.y-.96))/plane;
    front-=.092*sq(clamp(eye.x+d.x*front,-1.,1.))/plane;
    bool windshield=front<wall;
    float3 pane=eye+d*min(front,wall);
    float3 N=unit(windshield?float3(.184*pane.x,.49,-1.):float3(side,.11,0.));
    float2 st=windshield?pane.xy:pane.zy;
    float incidence=pow5(1.-saturate(dot(N,d)));
    float sky=1.-f.forward.w;
    float roof=smoothstep(1.466,1.644,pane.y+.035*sq(pane.x));
    c*=mix(float3(.974,.99,.996),float3(.59,.765,.82),roof*(windshield?.84:.37));
    // Double reflection from the laminate, plus fine wiping haze and
    // isolated particles that flare only near the unoccluded solar image.
    float mu=saturate(dot(dir,f.sun.xyz));
    float nearSun=pow(mu,23.);
    float film=noise(st*float2(14.,27.))*.48+noise(st*float2(76.,49.))*.52;
    float dust=smoothstep(.78,.97,noise(st*472.));
    float wipe=noise(float2(length(st-float2(.54,.82))*603.,st.x*5.));
    float glare=sunlit*nearSun;
    float halo=exp(-length(delta)*12.);
    float trail=exp(-abs(delta.y+.004)*178.-abs(delta.x)*6.8);
    float3 warm=f.live.x>.5?f.beam.rgb/max(f.beam.r,1.e-3f):float3(1.,.66,.36);
    c+=(f.live.x>.5?warm:float3(1.,.63,.29))*k*sunlit*(halo*(.19+.17*film)+.074*trail);
    c+=(f.live.x>.5?warm:float3(1.,.705,.45))*k*glare*(.016+.029*wipe+.31*dust);
    c+=float3(.024,.034,.042)*k*sky*(.11+.26*film+incidence);
    if(windshield){
        // Reflect down to the padded dashboard. Reproject its lit surfaces
        // onto this frame, rejecting traffic, sky and the mirrors. Continue
        // the stitched brow and demister vent beyond the camera crop.
        float3 ray=reflect(d,N);
        float3 hit=pane+ray*((pane.y-1.02)/max(.08,-ray.y));
        float z=hit.z-.074*sq(hit.x)-.021*exp(-sq(sq((hit.x-.308)/.339)));
        float patch=smoothstep(-.768,-.694,z)*(1.-smoothstep(-.476,-.395,z))*
                    (1.-smoothstep(.88,.996,abs(hit.x)))*smoothstep(1.,1.077,pane.y);
        float3 local=hit-eye;
        local.yz=spin(local.yz,f.controls.z);
        float3 world=transform(local,f.driver.w);
        float2 pt=.5+.5*float2(dot(world,f.right.xyz),-dot(world,f.up.xyz)/f.up.w)/
                         (f.right.w*max(.001,dot(world,f.forward.xyz)));
        float4 dash=float4(hdr.sample(tap,pt,level(0.)));
        float visible=smoothstep(0.,.04,min(min(pt.x,pt.y),min(1.-pt.x,1.-pt.y)))*step(dash.w,-.12);
        float vent=exp(-sq((z+.662)*57.))*(1.-smoothstep(.56,.67,abs(hit.x)));
        float seam=exp(-sq((z+.497)*153.));
        float3 leather=float3(.046,.039,.031)*k*(.85+.34*film-.68*vent+.92*seam)*sky;
        float3 reflected=mix(leather,min(dash.rgb,float3(.098*k))*.85+.47*leather,visible*.65);
        c+=reflected*patch*(.24+.46*sunlit+.71*incidence);
    }else{
        float trim=exp(-sq((pane.y-1.079+.042*pane.z)*56.));
        c+=float3(.019,.019,.018)*k*(.19+.66*trim+incidence)*sky;
    }
    return c;
}
// Settle stair-steps on high-contrast edges along their own direction (FXAA).
float toneLuma(float3 c,float exposure){c*=exposure;c=c/(1.+c);return dot(c,float3(.299,.587,.114));}
float3 smoothEdges(float2 uv,float3 centre,constant Frame &f,texture2d<half> hdr){
    constexpr sampler tap(coord::normalized,address::clamp_to_edge,filter::linear);
    float2 t=1./f.viewport.xy;float e=f.live.y;
    float m=toneLuma(centre,e);
    float n=toneLuma(float3(hdr.sample(tap,uv+float2(0.,-t.y),level(0.)).rgb),e),s=toneLuma(float3(hdr.sample(tap,uv+float2(0.,t.y),level(0.)).rgb),e);
    float a=toneLuma(float3(hdr.sample(tap,uv+float2(t.x,0.),level(0.)).rgb),e),w=toneLuma(float3(hdr.sample(tap,uv-float2(t.x,0.),level(0.)).rgb),e);
    float lo=min(m,min(min(n,s),min(a,w))),hi=max(m,max(max(n,s),max(a,w)));
    if(hi-lo<max(.02f,hi*.10f))return centre;
    float ne=toneLuma(float3(hdr.sample(tap,uv+float2(t.x,-t.y),level(0.)).rgb),e),sw=toneLuma(float3(hdr.sample(tap,uv+float2(-t.x,t.y),level(0.)).rgb),e);
    float nw=toneLuma(float3(hdr.sample(tap,uv-t,level(0.)).rgb),e),se=toneLuma(float3(hdr.sample(tap,uv+t,level(0.)).rgb),e);
    float2 dir=float2(-((nw+ne)-(sw+se)),(nw+sw)-(ne+se));
    float small=max((nw+ne+sw+se)*.03125f,.0078f);
    dir=clamp(dir/(min(abs(dir.x),abs(dir.y))+small),float2(-8.),float2(8.))*t;
    float3 p=.5*(float3(hdr.sample(tap,uv+dir*(1./3.-.5),level(0.)).rgb)+float3(hdr.sample(tap,uv+dir*(2./3.-.5),level(0.)).rgb));
    float3 q=p*.5+.25*(float3(hdr.sample(tap,uv-dir*.5,level(0.)).rgb)+float3(hdr.sample(tap,uv+dir*.5,level(0.)).rgb));
    float l=toneLuma(q,e);
    return l<lo||l>hi?p:q;
}
kernel void grade(uint2 xy [[thread_position_in_grid]],constant Frame &f [[buffer(0)]],
           texture2d<half> hdr [[texture(0)]],texture2d<half> glow [[texture(1)]],
           texture2d<half,access::write> out [[texture(2)]],texture2d<float> cabin [[texture(3)]]){
    constexpr sampler tap(coord::normalized,address::clamp_to_edge,filter::linear,mip_filter::linear);
    float2 uv=(float2(xy)+.5)/f.viewport.xy,q=uv-.5;
    float r2=dot(q,q);
    uv-=q*r2*.008;
    float4 beauty=float4(hdr.sample(tap,uv,level(0)));
    float3 c=beauty.rgb;
    bool live=f.live.x>.5;
    if(live&&beauty.w>-.01){
        if(f.pose.w<.5)c=smoothEdges(uv,c,f,hdr);
        else{
            // Give back the edge contrast that averaging over frames takes away.
            float2 t=1./f.viewport.xy;
            float3 a=float3(hdr.sample(tap,uv+float2(0.,-t.y),level(0.)).rgb),b=float3(hdr.sample(tap,uv+float2(0.,t.y),level(0.)).rgb);
            float3 d=float3(hdr.sample(tap,uv+float2(t.x,0.),level(0.)).rgb),e=float3(hdr.sample(tap,uv-float2(t.x,0.),level(0.)).rgb);
            float3 lo=min(c,min(min(a,b),min(d,e))),hi=max(c,max(max(a,b),max(d,e)));
            c=clamp(c+(c-(a+b+d+e)*.25)*.42,lo,hi);
        }
    }
    float sunlit=0.;
    float2 lens=uv;
    if(f.driveInfo.x>0.){
        float3 S=f.sun.xyz;
        float solar=dot(S,f.forward.xyz);
        float2 disc=.5+float2(dot(S,f.right.xyz),-dot(S,f.up.xyz)/f.up.w)*.5/(f.right.w*max(.001,solar));
        float flux=0.;
        float inView=smoothstep(.05,.35,solar)*(1.-smoothstep(.46,.56,max(abs(disc.x-.5),abs(disc.y-.5))))*f.sun.w;
        if(inView>0.){
            float footprint=log2(f.viewport.x/330.);
            for(int j=-2;j<=2;j++)
                flux+=float(glow.sample(tap,disc+float2(.002*j,0.),level(footprint)).r);
            // The direct solar streak can wink through leaves, while the veil
            // and cabin respond to a much larger patch of the bright sky.
            float broad=float(glow.sample(tap,disc,level(footprint+3.1)).r);
            if(live){flux*=f.live.y*1.5;broad*=f.live.y*1.5;}
            float skyFill=smoothstep(.016,.79,broad);
            sunlit=(.85*skyFill+.15*smoothstep(.54,4.2,flux))*inView;
            flux*=inView;
        }
        float2 delta=(uv-disc)*float2(1.,f.up.w);
        if(beauty.w>.001){
            // Screen-space reflection broken up by coarse asphalt and shallow puddles.
            float3 d=unit(viewVector(float2(xy),f));
            float3 p=f.eye.xyz+d*(((f.driveInfo.x>1.?f.driver.y:2.46)-f.eye.y)/min(-.0001,d.y));
            float2 ripple=float2(noise(p.xz*6.3),noise(p.zx*8.5))-.5;
            float2 mirror=uv+float2(0.,d.y/(f.up.w*f.right.w*dot(d,f.forward.xyz)));
            float3 reflected=0.;
            for(int j=-5;j<=5;++j) {
                float2 offset=float2(.005,.036)*ripple+float2(.0008*j,.012*j);
                reflected+=min(float3(3.),float3(hdr.sample(tap,mirror+offset,level(0.)).rgb))/11.;
            }
            float wet=beauty.w*(.10+.56*pow5(saturate(1.+d.y)));
            c=mix(c,reflected,wet);
        }
        float r=length(delta),film_=live?.42/f.live.y:1.;
        c+=(live?f.beam.rgb/max(f.beam.r,1.e-3f):float3(1.,.48,.17))*film_*sunlit*(.135*exp(-5.*r)+.30*exp(-16.*r));
        c+=float3(.34,.36,.49)*film_*smoothstep(.54,4.2,flux)*exp(-abs(delta.y)*570.-abs(delta.x)*8.)*.42;
        // Specks on the windscreen catch the sun near the axis of the lens.
        if(f.driveInfo.x==1.){
            float motes=smoothstep(.78,.97,noise(lens*float2(840.,470.)));
            c+=float3(.15,.09,.05)*exp(-r*9.)*sunlit*motes;
        }
        float2 ghost=(uv-.5+(disc-.5)*.72)*float2(1.,f.up.w);
        c+=float3(.025,.061,.058)*film_*sunlit*exp(-sq(length(ghost)*24.));
        float t=f.eye.w;
        lens=.5+(uv-.5)*.986+float2(.0016*sin(t*2.24),.0021*sin(t*6.1)+.001*sin(t*13.7));
        if(f.driveInfo.z>0.){
            // Reflected light comes from this frame's dash, including the wheel
            // and gauge cluster, so it changes with input, sun direction and shade.
            if(beauty.w<0.){
                float2 radius=float2(.00102,.00181)*(-beauty.w);
                float3 soft=c*2.;
                for(int j=0;j<8;j++){
                    float a=float(j)*pi*.25;
                    soft+=float3(hdr.sample(tap,uv+radius*float2(cos(a),sin(a)),level(0.)).rgb);
                }
                c=mix(c,soft*.1,.75);
            }else{
                c=autoGlass(c,uv,sunlit,delta,f,hdr);
            }
        }else if(f.driveInfo.x==1.){
            float4 reflection=cabin.sample(tap,float2(lens.x,.766+(.84-lens.y)*.78));
            c+=reflection.rgb*.045*smoothstep(.43,.89,uv.y)*(.4+sunlit);
        }
        if(!live){
            c*=float3(1.23,1.12,1.01);
            c*=mix(float3(.54,.71,.78),float3(1.),smoothstep(-.05,.33,uv.y));
        }
        lens.y-=.016*smoothstep(23.,39.,t);
        lens.x+=.025*smoothstep(23.,39.,t)-.028*smoothstep(1.,5.,t)*(1.-smoothstep(5.,10.,t));
    }
    if(live){
        // One stop of latitude either side of the exposure set on the CPU, then a photographic curve.
        float3 soft=0.;
        for(int i=1;i<6;i++)soft+=float3(glow.sample(tap,uv,level(float(i))).rgb)*.2;
        c+=soft*(.035+.05*f.beam.w)*min(1.f,2.2/max(f.live.y,.3f));
        // The lens opens up in shade and closes down in glare, part of the way as eyes do.
        float seen=exp2(float(glow.sample(tap,float2(.5),level(24.)).a))*f.live.y;
        c*=f.live.y*clamp(pow(middle(f)/max(seen,1.e-4f),.58),.5,3.4)*(1.-.36*r2);
        float l=dot(c,float3(.2126,.7152,.0722));
        // Open the shadows as a camera's own processing does.
        c=max(mix(float3(l),c,1.04),float3(0.))*(1.+(.75-.55*f.beam.w)*exp(-7.*l));
        c=film(c);
        float h=smoothstep(.72,1.15,max(c.r,max(c.g,c.b)));
        c=mix(c,float3(dot(c,float3(.3,.59,.11))),h*.35);
        c=select(1.055*pow(max(c,float3(1.e-6)),float3(1./2.4))-.055,c*12.92,c<=float3(.0031308));
        c+=(hash21(float2(xy)+fract(f.eye.w*1.17)*64.)-.5)*.010;
        out.write(half4(half3(c),1.h),xy);
        return;
    }
    float3 bloom=0.;
    for(int i=0;i<6;i++)bloom+=float3(glow.sample(tap,uv,level(float(i)+.6)).rgb)*(.026-i*.0026);
    for(int j=-4;j<=4;j++)bloom+=float3(glow.sample(tap,uv+float2(.011*j,0),level(2)).rgb)*float3(.0008,.0014,.0025);
    c+=bloom*float3(1.2,1.,.94);
    float exposure=mix(.78,1.52,f.forward.w)*(.98-.32*r2)*(.97-.003*f.settings.w);
    c*=exposure;
    // A mild iris response when the lens turns toward the setting sun.
    float angle=saturate(dot(f.forward.xyz,f.sun.xyz));
    c*=1.-.37*pow(angle,6.)*(1.-f.forward.w)*f.sun.w;
    float3 graded=filmic(c);
    float luma=dot(graded,float3(.2126,.7152,.0722));
    graded=mix(float3(luma),graded,.89);
    graded=pow(saturate(graded),float3(.45455));
    if(f.driveInfo.x==1.){
        float4 trim=cabin.sample(tap,lens);
        for(int j=0;j<8;j++){
            float a=float(j)*pi*.25;
            trim+=cabin.sample(tap,lens+.0013*float2(cos(a),1.78*sin(a)));
        }
        trim/=9.;
        graded=graded*(1.-trim.a)+trim.rgb*(.63+.24*sunlit);
    }
    float grain=(hash21(float2(xy)+fract(f.eye.w*1.17)*64.)-.5)*.013;
    graded=graded*.972+float3(.023,.024,.031)+grain;
    out.write(half4(half3(graded),1.h),xy);
}
