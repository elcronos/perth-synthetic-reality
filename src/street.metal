// Materials and light for the streets outside the hand-made foreshore strip. perth.metal includes
// this file (shaderSource in main.mm resolves the include). Kinds match street::Kind in C++.

// Small tileable noise with mips, made once at launch: four independent fractal fields.
constexpr sampler tiled(coord::normalized,address::repeat,filter::linear,mip_filter::linear,max_anisotropy(4));
constexpr sampler smoothClamp(coord::normalized,address::clamp_to_edge,filter::linear);
float hash11(float p){p=fract(p*.1031);p*=p+33.33;p*=p+p;return fract(p);}
float3 hash32(float2 p){float3 q=fract(p.xyx*float3(.1031,.1030,.0973));q+=dot(q,q.yxz+33.33);return fract((q.xxy+q.yzz)*q.zyx);}
// Packed codes reach 2^24, where adding a half before truncating would round odd numbers up.
int whole(float v){return int(v<8388608.?v+.5:v);}
float edgeAA(float d,float w){return saturate(d/max(w,1.e-4f)+.5);}
constant float layerMetres[28]={3.,3.,3.6,2.4,2.07,2.6,2.6,2.4,1.6,3.,2.4,2.24,1.92,1.92,2.,3.,2.4,3.,2.4,2.4,4.,4.,3.,3.,1.92,2.4,1.2,1.6};

// Daylight -------------------------------------------------------------------------------------
// The table holds clear-sky radiance by angle from the sun's azimuth and by elevation.
float3 skyRadiance(float3 d,constant Frame &f,texture2d<float> table){
    float e=asin(clamp(d.y,-1.,1.));
    float2 h=d.xz/max(length(d.xz),1.e-5f);
    float u=acos(clamp(dot(h,f.azimuth.xy),-1.,1.))/pi;
    float v=sign(e)*sqrt(abs(e)/(.5*pi))*.5+.5;
    float2 size=float2(96.,80.);
    return table.sample(smoothClamp,(float2(u,v)*(size-1.)+.5)/size,level(0.)).rgb+f.glow.rgb*(1.-.75*saturate(d.y));
}
// Irradiance over pi. The filmed golden hour keeps its original two-colour ambient.
float3 irradiance(float3 n,constant Frame &f){
    if(f.live.x<.5){
        float skylight=saturate(.52+.48*n.y);
        float3 day=mix(float3(.122,.108,.108),float3(.308,.365,.474),skylight);
        return mix(day,float3(.023,.036,.082)*(.5+skylight),f.forward.w);
    }
    float3 d=float3(dot(n.xz,f.azimuth.xy),n.y,n.z*f.azimuth.x-n.x*f.azimuth.y);
    float3 c=f.sh[0].xyz*.282095+.488603*(f.sh[1].xyz*d.y+f.sh[2].xyz*d.z+f.sh[3].xyz*d.x)
        +1.092548*(f.sh[4].xyz*d.x*d.y+f.sh[5].xyz*d.y*d.z+f.sh[7].xyz*d.x*d.z)
        +f.sh[6].xyz*.315392*(3.*d.z*d.z-1.)+f.sh[8].xyz*.546274*(d.x*d.x-d.y*d.y);
    return max(c,0.)/pi;
}
// Radiance of a white surface facing the sun.
float3 sunWhite(constant Frame &f){return f.live.x<.5?float3(3.76,1.89,.79)*(1.-f.forward.w):f.beam.rgb/pi;}
// How much sky a point between buildings can see: the open share at street level, its lean east and
// south, and the height where the view clears (streets/openness.py).
float openness(float3 p,float3 n,constant Frame &f,texture2d<float> open,texture2d<float> levels){
    float2 uv=(p.xz-f.region.xy)*f.region.zw;
    if(any(uv<0.)||any(uv>1.))return 1.;
    float4 o=open.sample(smoothClamp,uv,level(0.));
    float g=levels.sample(smoothClamp,uv,level(0.)).r,top=o.a*280.;
    float t=saturate((p.y-g)/max(top-g,1.));
    float base=saturate(o.r+dot(n.xz,o.gb*2.-1.)*.55*(1.-o.r)*1.6);
    return mix(max(base,.04),1.,t*t*(3.-2.*t));
}
// The Northbridge Tunnel: where a point lies in it, from the map that src/street_tunnel.hpp makes. That holds metres
// from the right-hand wall, the height of the road, the heading, and metres since the entrance up to 240, then 480 less
// the metres to the exit. porch: 1 at a portal, and 0 where its lamps no longer light the road in front of it.
struct Tube {float within,right,up,from,to,porch;float2 way;};
Tube tubeAt(float3 p,constant Frame &f,texture2d<float> bores){
    Tube t;t.within=0.;t.right=0.;t.up=0.;t.from=0.;t.to=0.;t.porch=0.;t.way=float2(1.,0.);
    float2 uv=(p.xz-f.bore.xy)*f.bore.zw;
    if(f.bore.z<=0.||any(uv<=0.)||any(uv>=1.))return t;
    float4 b=bores.sample(smoothClamp,uv,level(0.));
    t.right=b.r;t.up=p.y-b.g;t.from=b.a;t.to=480.-b.a;t.way=float2(sin(b.b),-cos(b.b));
    if(t.up>-.7&&t.up<5.5&&b.r>-1.3){
        float deep=min(t.from,t.to);
        if(deep>0.)t.within=1.;
        else{float near=smoothstep(-8.5,0.,deep);t.porch=near*near;}
    }
    return t;
}
// The share of the view that is open sky and street, through the nearer portal.
float tubeSky(Tube t,float3 n){
    float ahead=dot(n.xz,t.way),a=t.from,b=t.to;
    float round_=.5*max(1.-a/sqrt(a*a+27.),1.-b/sqrt(b*b+27.));
    return round_*(1.-abs(ahead))+(ahead<0.?min(.5f,21./(a*a+42.)):min(.5f,21./(b*b+42.)))*abs(ahead);
}
// Rows of lamps under the ceiling: one all the way, one near the ends, and three double rows inside each portal, amber at
// the entrance, that go out after dark. Light over pi, times the distance.
struct Rows {float3 a,b,c;};
Rows rowsOf(Tube t,constant Frame &f){
    float k=f.boreLight.x,day=f.boreLight.y;
    Rows r;r.a=float3(1.,.95,.87)*k;
    r.b=r.a*.5*max(1.-smoothstep(196.,208.,t.from),1.-smoothstep(142.,156.,t.to));
    float amber=.22*(1.-smoothstep(212.,226.,t.from))+.26*(1.-smoothstep(145.,157.,t.from))+.52*(1.-smoothstep(84.,96.,t.from));
    r.c=(float3(1.,.47,.11)*1.2*amber+float3(1.,.95,.87)*.85*(1.-smoothstep(55.,66.,t.to)))*k*day;
    return r;
}
float rowLight(Tube t,float2 n,float at){
    float2 v=float2(at-t.right,5.08-t.up);
    float r=max(length(v),.30);
    return max(v.y,0.f)*max(dot(n,v),0.f)/(r*r*r);
}
float3 tubeLight(Tube t,float3 n,constant Frame &f){
    Rows r=rowsOf(t,f);
    float2 q=float2(dot(n.xz,float2(t.way.y,-t.way.x)),n.y);
    float3 c=r.a*rowLight(t,q,4.2)+r.b*rowLight(t,q,8.8)+r.c*(rowLight(t,q,2.9)+rowLight(t,q,6.5)+rowLight(t,q,10.1));
    return c+(r.a+r.b+3.*r.c)*float3(.026,.0235,.019); // and what the walls and the road pass on
}
// Close shadows from their own map around the viewer, then the wide one.
float3 nearSun(float3 p,constant Frame &f){
    p-=f.nearC.xyz;
    return float3(dot(p,f.nearX.xyz)/f.nearX.w,dot(p,f.nearY.xyz)/f.nearY.w,.5+dot(p,f.sun.xyz)/1600.);
}
float sunlight(float3 p,float3 n,constant Frame &f,depth2d<float> wide,depth2d<float> close){
    if(f.sun.w<=0.)return 0.;
    if(f.nearX.w>0.){
        constexpr sampler pc(coord::normalized,address::clamp_to_edge,filter::linear,compare_func::greater_equal);
        // Lift the point off its own surface by as much as the texels of the map are wide, seen from the sun.
        float nl=dot(n,f.sun.xyz),texel=2.*f.nearX.w/float(close.get_width());
        float3 c=nearSun(p+n*(.012+2.1*texel*sqrt(max(0.f,1.-nl*nl))),f);
        float inside=max(abs(c.x),abs(c.y));
        if(inside<.97){
            float2 uv=c.xy*float2(.5,-.5)+.5,r=1.3/float2(close.get_width());
            float z=c.z+(.012+.6*texel)/1600.,s=0.;
            s+=close.sample_compare(pc,uv+r*float2(.36,.93),z)+close.sample_compare(pc,uv+r*float2(-.93,.36),z);
            s+=close.sample_compare(pc,uv+r*float2(-.36,-.93),z)+close.sample_compare(pc,uv+r*float2(.93,-.36),z);
            s+=close.sample_compare(pc,uv,z);
            return s*.2*f.sun.w;
        }
    }
    return shadeAt(p,n,f,wide);
}
// The people close by have a shadow map of their own, with texels of a few millimetres. Returns the light that
// reaches a point on one of them, and how much that counts: nothing outside the map.
float3 portSun(float3 p,constant Frame &f){
    p-=f.portC.xyz;
    return float3(dot(p,f.portX.xyz)/f.portX.w,dot(p,f.portY.xyz)/f.portY.w,.5+dot(p,f.sun.xyz)/40.);
}
float2 portraitSun(float3 p,float3 n,constant Frame &f,depth2d<float> map){
    if(f.portX.w<=0.||f.sun.w<=0.)return float2(0.);
    constexpr sampler pc(coord::normalized,address::clamp_to_edge,filter::linear,compare_func::greater_equal);
    float nl=dot(n,f.sun.xyz),texel=2.*f.portX.w/float(map.get_width());
    float3 c=portSun(p+n*(.0012+2.6*texel*sqrt(max(0.f,1.-nl*nl))),f);
    float inside=max(abs(c.x),abs(c.y));
    if(inside>=.98)return float2(0.);
    float2 uv=c.xy*float2(.5,-.5)+.5,r=2.1/float2(map.get_width());
    float z=c.z+(.0015+texel)/40.,s=map.sample_compare(pc,uv,z);
    for(int i=0;i<8;i++){
        float a=2.39996*float(i)+.6;
        s+=map.sample_compare(pc,uv+r*sqrt((float(i)+.6)/8.)*float2(cos(a),sin(a)),z);
    }
    return float2(s/9.*f.sun.w,1.-smoothstep(.90,.98,inside));
}

// Surfaces --------------------------------------------------------------------------------------
struct Skin {
    float3 albedo; float f0;     // f0 below zero marks bare metal
    float3 normal; float sun;    // share of direct sun left after the material's own shading
    float3 emit; float ao,rough;
};
Skin plainSkin(float3 c,float3 n,float rough){
    Skin s;s.albedo=c;s.f0=.04;s.normal=n;s.sun=1.;s.emit=float3(0.);s.ao=1.;s.rough=rough;return s;
}
// Whether a face is seen from behind: its smooth normal points away while the face itself looks at the eye. Round the
// edge of a shape the smooth normal alone would often say so. place may be measured from anywhere.
bool fromBehind(float3 place,float3 smooth_,float3 e){
    float3 g=cross(dfdx(place),dfdy(place));
    return dot(smooth_,e)>0.&&dot(g,smooth_)*dot(g,e)>0.;
}
Surface packSkin(Skin s,int m){
    Surface o;float3 n=s.normal;
    o.base=half4(half3(s.albedo),half(s.f0));
    o.normal=half4(half2(n.xy),half((n.z<0.?-1.:1.)*(m+1)),half(s.sun));
    o.extra=half4(half3(min(s.emit,float3(60.))),half(floor(saturate(s.ao)*15.+.5)+clamp(s.rough,.02,.98)));
    return o;
}
Skin blendSkin(Skin a,Skin b,float t){
    Skin s;s.albedo=mix(a.albedo,b.albedo,t);s.f0=mix(a.f0,b.f0,t);s.normal=unit(mix(a.normal,b.normal,t));
    s.sun=mix(a.sun,b.sun,t);s.emit=mix(a.emit,b.emit,t);s.ao=mix(a.ao,b.ao,t);s.rough=mix(a.rough,b.rough,t);return s;
}
struct Texel {float3 c; float3 d;};
Texel layerAt(int k,float2 uv,texture2d_array<float> colour,texture2d_array<float> detail){
    Texel t;float2 q=uv/layerMetres[k];
    t.c=colour.sample(tiled,q,uint(k)).rgb;t.d=detail.sample(tiled,q,uint(k)).rgb;return t;
}
// Two rotated copies blended by noise, so grass, asphalt and sand never show a grid.
Texel scattered(int k,float2 p,texture2d_array<float> colour,texture2d_array<float> detail,texture2d<float> noises){
    float w=smoothstep(.35,.65,noises.sample(tiled,p*.037).g);
    Texel a=layerAt(k,p,colour,detail),b=layerAt(k,float2(.7986*p.x-.6018*p.y,.6018*p.x+.7986*p.y)+3.7,colour,detail);
    a.c=mix(a.c,b.c,w);a.d=mix(a.d,b.d,w);return a;
}

// One room behind the glass. at: metres in the room's own cell; ray: sideways and up per metre in.
float3 room(float2 at,float2 size,float2 ray,float deep,float id,float style,float3 day,float lit,float night){
    float3 h=hash32(float2(id,style*3.7+1.3));
    float tx=ray.x>0.?(size.x-at.x)/ray.x:ray.x<0.?-at.x/ray.x:1.e4;
    float ty=ray.y>0.?(size.y-at.y)/ray.y:ray.y<0.?-at.y/ray.y:1.e4;
    float t=min(min(tx,ty),deep);
    float2 q=at+ray*t;
    float3 paint=mix(float3(.62,.60,.56),mix(float3(.72,.66,.55),float3(.50,.56,.60),h.y),h.x*.7);
    float3 c;float lamp=0.;
    if(t==ty&&ray.y>0.){
        c=float3(.74);
        float2 g=abs(fract(float2(q.x,t)/float2(1.8,2.4))-.5);
        lamp=step(g.x,.34)*step(g.y,.09);
    }else if(t==ty)c=mix(float3(.24,.22,.21),float3(.42,.31,.21),step(.55,h.z));
    else if(t==tx)c=paint*.82;
    else{
        // Shelves, desks and people read as darker shapes low on the far wall.
        float2 k=float2(floor(q.x*1.4),id);
        float tall=.55+1.1*hash21(k);
        c=mix(paint,paint*(.25+.5*hash21(k+7.))*mix(float3(1.),hash32(k+3.)*1.4+.3,.55),step(q.y,tall));
    }
    float fall=exp(-t*.32);
    float3 glow=mix(float3(1.,.80,.56),float3(.96,.97,1.),step(.42,h.z))*mix(.7,1.25,h.x);
    // Room lights hardly show against the sun outside.
    float3 light=day*(.10+.55*fall)+glow*lit*mix(.025,.055,night);
    return c*light+lamp*glow*lit*mix(.22,.44,night);
}

// Perth's bricks are browner than the picture of them, as measured on the photographs.
float3 fired(float3 c){return mix(float3(dot(c,float3(.21,.72,.07))),c,.84)*float3(.95,1.08,.99);}
// The wall shader: one quad per wall becomes floors of windows with recessed glass, frames, blinds,
// furnished rooms and shopfronts. Rays are traced into each opening, so depth and shadow are right
// from any angle without extra triangles.
// A block of rooms seen from afar: how many have lights on, how many have blinds down, and a tone of its own.
// One room answers just as it does close up.
float3 roomGroup(float2 cell,float size,float often,float veiled,float seed,float3 N){
    float2 g=floor(cell/size);
    float id=g.x*1.71+g.y*31.7+seed*2.3+N.x*17.+N.z*71.+(size-1.)*13.7;
    float h=hash11(id*1.31+5.),bl=hash11(id*2.17+1.),tone=hash32(float2(id,seed*3.7+1.3)).z;
    if(size<1.5){float w=hash11(id+9.);return float3(step(h,often)*(.28+1.05*w*w),step(bl,veiled),tone);} // most rooms are dim, a few bright
    float2 p=saturate(float2(often,veiled));
    return float3(saturate(p+(float2(h,bl)*2.-1.)*1.73*sqrt(p*(1.-p))/size)*float2(.9,1.),tone);
}
Skin facade(float3 P,float3 N,float2 vuv,float4 wallData,float code,constant Frame &f,constant float4 *styles,
            float sunHere,float sky,texture2d_array<float> colour,texture2d_array<float> detail,texture2d<float> noises){
    int bits=whole(code);
    int style=bits%128;
    float seed=float((bits/128)%128);
    int fl=(bits/16384)%32;
    float vTint=float(bits/524288)/31.;
    float4 s0=styles[style*8],s1=styles[style*8+1],s2=styles[style*8+2],s3=styles[style*8+3];
    float4 s4=styles[style*8+4],s5=styles[style*8+5],s6=styles[style*8+6],s7=styles[style*8+7];
    float3 V=f.eye.xyz-P;float dist=length(V);V/=dist;
    float3 T=float3(-N.z,0.,N.x);
    // The wall's bay width also carries the number of bays, 64 apart.
    float count=floor(wallData.x/64.),bay=wallData.x-64.*count,bay0=bay,floorH=wallData.y,H=wallData.z,gH=wallData.w,night=f.live.x<.5?f.forward.w:f.beam.w,evening=f.bounce.w;
    int flags=int(s2.y+.5);
    bool front=(fl&1)!=0,party=(fl&2)!=0;
    bool curtain=(flags&1)!=0,slab=(flags&2)!=0,arch=(flags&4)!=0,open=(flags&8)!=0,ribbon=(flags&16)!=0,fins=(flags&32)!=0;
    bool pointed=(flags&64)!=0,trim=(flags&256)!=0;
    float2 uv=float2(vuv.x*bay,vuv.y);
    float2 px=float2(length(float2(dfdx(uv.x),dfdy(uv.x))),length(float2(dfdx(uv.y),dfdy(uv.y))))+1.e-4;

    // Palette and weathering for this building.
    float3 vary=hash32(float2(seed,11.3));
    float3 tint=s3.rgb*(1.+(vTint-.5)*.16)*mix(float3(1.),float3(1.05,1.,.94),vary.x-.5);
    int layer=int(s2.z+.5);
    float m=layerMetres[layer];
    float2 tuv=uv/m+vary.xy;
    float3 tex=colour.sample(tiled,tuv,uint(layer)).rgb;
    float3 det=detail.sample(tiled,tuv,uint(layer)).rgb;
    float dirt=noises.sample(tiled,float2(uv.x*.021+vary.z,uv.y*.034)).r,streak=noises.sample(tiled,float2(uv.x*.16,uv.y*.006+vary.x)).g;
    if(layer==12)tex=fired(tex);
    float3 wall=tex*tint*tint;
    wall*=mix(1.,.74+.5*dirt,.55)*mix(1.,.80+.4*streak,.4);
    wall*=1.-.28*exp(-max(vuv.y,0.)*1.6)*(.5+dirt);
    float2 bump=(det.xy*2.-1.)*saturate(1.4-px.x*26.);
    Skin w=plainSkin(wall,unit(N+T*bump.x+float3(0.,-bump.y,0.)),saturate(det.z));

    // Which cell of the facade is this?
    float v=vuv.y,vg=v-gH;
    bool atGround=v<gH&&gH>0.;
    float fi=floor(vg/floorH),cy=vg-fi*floorH,levels=floor((H-gH)/floorH+.02);
    float bi=floor(vuv.x),cx=(vuv.x-bi)*bay;
    bool band=!atGround&&(fi>=levels||fi<0.);
    float x0=(1.-s0.z)*.5*bay,x1=bay-x0,y0=s1.x*floorH,y1=s1.y*floorH,d=s0.w;
    int mode=int(s3.w+.5);
    float mull=max(s1.z,1.f),transom=s1.w,frameW=s2.x;
    float id=bi*1.37+fi*57.13+seed*3.1+N.x*91.+N.z*37.;
    bool wide=s0.z>.985,shop=false,blank=party||s0.z<.01,roller=false;
    float roomDeep=5.2;
    if(atGround){
        fi=-1.;cy=v;y0=.02;y1=gH;
        float unit_=mode==2?max(1.f,round(3./bay)):max(1.f,round(4.6/bay));
        bi=floor(vuv.x/unit_);
        float wd=bay*unit_;
        cx=(vuv.x/unit_-bi)*wd;
        id=bi*2.31+seed*5.7+N.x*63.+N.z*29.;
        bay=wd;
        float r=hash11(id);
        if(!front){
            // Side lanes and yards: plain wall, now and then a roller door.
            blank=true;wide=false;open=false;curtain=false;
            if(r>.72&&wd>3.&&!party){x0=wd*.5-1.3;x1=wd*.5+1.3;y0=0.;y1=2.9;d=.12;blank=false;roller=true;mull=1.;}
        }else if(mode==1){
            shop=true;wide=false;curtain=false;arch=false;ribbon=false;
            x0=.16;x1=wd-.16;y0=r>.5?.42:.06;y1=min(gH-1.05f,3.05f);d=.10+.5*step(.7,r);mull=max(2.f,floor(wd/1.5));transom=.82;frameW=.045;roomDeep=7.5;
        }else if(mode==2){
            wide=false;curtain=false;arch=false;ribbon=false;
            x0=.11;x1=wd-.11;y0=.03;y1=gH-.7;d=.35;mull=max(1.f,floor(wd/1.6));transom=.5;frameW=.04;roomDeep=9.;
        }else{
            wide=false;curtain=false;ribbon=false;
            arch=mode==3;x0=wd*.24;x1=wd*.76;y0=r>.6?.05:1.0;y1=gH*.80;d=.45;mull=2.;transom=.68;
            float joint=abs(fract(v/.62)-.5)*.62; // rusticated base
            w.albedo*=mix(.60,1.,smoothstep(0.,.03,.31-joint));
        }
    }
    if(band)blank=true;
    float3 r=float3(dot(V,T),V.y,max(dot(V,N),.03f));
    float2 ray=-r.xy/r.z;
    float2 slope=float2(dot(f.sun.xyz,T),f.sun.y)/max(dot(f.sun.xyz,N),.02f);

    // Fins stand in front of the glass line, so the eye and the sun may meet one first.
    float finHit=0.,finShade=1.;
    if(fins&&!atGround&&!blank){
        float reach=.42,e=cx-ray.x*reach,sx=cx+slope.x*reach;
        finHit=max(edgeAA(-e,px.x),edgeAA(e-bay,px.x));
        finShade=1.-.85*max(edgeAA(-sx,.05),edgeAA(sx-bay,.05));
    }
    float2 q=float2(cx,cy);
    float ax=wide?1.:edgeAA(cx-x0,px.x)*edgeAA(x1-cx,px.x),ay=edgeAA(cy-y0,px.y)*edgeAA(y1-cy,px.y);
    if(arch&&!blank){
        float R=(x1-x0)*.5,k=cy-(y1-(pointed?1.732*R:R)),off=cx-(x0+x1)*.5;
        if(k>0.)ay*=edgeAA(pointed?2.*R-length(float2(abs(off)+R,k)):R-length(float2(off,k)),max(px.x,px.y));
    }
    float inside=blank?0.:ax*ay;

    // The wall itself: spandrels, slab edges, fascia boards.
    if(curtain&&!atGround&&!blank){
        w.albedo=s4.rgb*s4.rgb;w.normal=N;w.rough=.22;w.f0=.05+.5*s4.w;
        if(int(s2.w+.5)==3){w.albedo=colour.sample(tiled,uv/2.4,3u).rgb*s4.rgb;w.rough=.45;w.f0=.04;}
    }else if(!blank&&!atGround&&s7.y>.5&&!ribbon&&!trim&&cx>x0&&cx<x1){w.albedo=s4.rgb*s4.rgb;w.rough=.4;w.normal=N;}
    if(trim&&!party){
        // Pale dressings: around each opening, at each floor, and as toothed quoins at the corners.
        float e=0.;
        if(!blank&&!shop&&!roller){
            float R=(x1-x0)*.5,off=abs(cx-(x0+x1)*.5),k=cy-(y1-(pointed?1.732*R:R));
            float beyond=arch&&k>0.?(pointed?length(float2(off+R,k))-2.*R:length(float2(off,k))-R):max(off-R,max(y0-cy,cy-y1));
            e=edgeAA(.23-beyond,max(px.x,px.y));
        }
        float last=min(vuv.x,count-vuv.x)*bay0,course=atGround?gH-v:min(cy,abs(H-.3-v));
        if((fl&8)==0)e=max(e,edgeAA((fract(v/.84)<.5?.64:.38)-last,px.x));
        e=max(e,edgeAA(.15-abs(course),px.y));
        float3 stone=s4.rgb*s4.rgb*colour.sample(tiled,uv*.5,14u).rgb/float3(.477,.396,.253)*(.74+.42*dirt);
        w.albedo=mix(w.albedo,stone,e);
    }
    if(slab&&!atGround&&!blank)w.albedo=mix(w.albedo,float3(.62,.61,.58),edgeAA(.24-cy,px.y)*.8);
    if(shop){
        float e=edgeAA(cy-y1-.08,px.y)*edgeAA(gH-.16-cy,px.y);
        float3 h=hash32(float2(floor(id*7.),4.4));
        float3 board=h.x<.35?float3(.055,.06,.065):h.x<.6?float3(.80,.79,.75):mix(float3(.45,.07,.05),mix(float3(.05,.16,.30),float3(.07,.24,.16),h.z),h.y);
        w.albedo=mix(w.albedo,board,e);w.rough=mix(w.rough,.45,e);w.normal=unit(mix(w.normal,N,e));w.emit+=board*e*night*.05;
    }
    if(roller){
        float rib=sin(cy*78.)*saturate(1.2-px.y*40.);
        w.albedo=mix(w.albedo,float3(.42,.43,.43)*(1.+.12*rib),inside);w.rough=mix(w.rough,.5,inside);
        inside=0.;
    }
    Skin out=w;
    if(inside>.002){
        float th=1.e3;float3 side=N;
        if(!wide){
            float tx=ray.x>0.?(x1-cx)/ray.x:(x0-cx)/min(ray.x,-1.e-4f);
            if(tx<th){th=tx;side=-sign(ray.x)*T;}
        }
        float ty=ray.y>0.?(y1-cy)/ray.y:(y0-cy)/min(ray.y,-1.e-4f);
        if(ty<th){th=ty;side=float3(0.,-sign(ray.y),0.);}
        Skin c;
        if(th<d){
            // The side of the opening. It sees less sky the deeper it goes.
            float2 l=q+(ray+slope)*th;
            float lit=(wide||(l.x>x0&&l.x<x1))&&l.y>y0&&l.y<y1?1.:0.;
            c=plainSkin(curtain?s6.rgb*s6.rgb:wall*.92,side,.8);
            c.sun=dot(side,f.sun.xyz)>0.?lit:0.;c.ao=mix(.85,.5,th/d);
        }else{
            float2 p=q+ray*d,l=p+slope*d;
            float soft=.015+d*.02;
            float lit=finShade*(wide?1.:edgeAA(l.x-x0,soft)*edgeAA(x1-l.x,soft))*edgeAA(l.y-y0,soft)*edgeAA(y1-l.y,soft);
            float paneW=(wide?bay:x1-x0)/mull,a=(wide?p.x:p.x-x0)/paneW,k=floor(a);
            float fx=min(fract(a),1.-fract(a))*paneW;
            float bar=edgeAA(frameW*.5-fx,px.x),rail=edgeAA(frameW*.8-min(p.y-y0,y1-p.y),px.y);
            if(transom>0.)rail=max(rail,edgeAA(frameW*.4-abs(p.y-mix(y0,y1,transom)),px.y));
            float frame=max(bar,rail);
            float3 pane=hash32(float2(id+k*3.1,seed+floor(p.y/2.6)*step(4.,y1-y0)));
            float2 wob=(noises.sample(tiled,float2(uv.x*.05,uv.y*.043)+pane.xy).rg-.5)*.020+(pane.xy-.5)*.012;
            float3 gn=unit(N+T*wob.x+float3(0.,wob.y,0.));
            float nv=saturate(dot(gn,V)),F=s4.w+(1.-s4.w)*pow5(1.-nv);
            // The room behind.
            float cells=atGround?1.:curtain||ribbon?max(1.f,round(3.6/bay)):1.;
            float ri=floor((bi+p.x/bay)/cells),rw=bay*cells,rx=((bi+p.x/bay)/cells-ri)*rw;
            float rid=ri*1.71+fi*31.7+seed*2.3+N.x*17.+N.z*71.;
            float awake=hash11(rid*1.31+5.);
            float glow=hash11(rid+9.),on=step(awake,shop?.35+.6*evening:(evening*1.9+.12*step(.5,s6.w))*s6.w*mix(1.,.72,night))*(shop?.65+.5*glow:.28+1.05*glow*glow);
            if(open){rw=60.;rx=uv.x-60.*floor(uv.x/60.);roomDeep=16.;on=.35;}
            float3 shine=irradiance(N,f)*sky;
            float3 dayIn=shine*1.5+sunWhite(f)*lit*sunHere*.11;
            float3 inner=room(float2(rx,p.y),float2(rw,floorH-.22+(atGround?gH-floorH:0.)),ray,roomDeep,rid,seed,dayIn,on,night);
            float bl=hash11(rid*2.17+1.);
            if(!shop&&!open&&bl<s5.w){
                // Blinds and curtains.
                float drop=mix(.12,1.,pow(bl/max(s5.w,.01f),.7));
                float slat=curtain||ribbon?.92+.08*sin(p.y*90.)*saturate(1.-px.y*30.):.85+.15*sin(rx*26.+3.*sin(p.y*.7));
                float hang=edgeAA(p.y-(y1-drop*(y1-y0)),px.y);
                float3 cloth=mix(float3(.62,.60,.55),float3(.46,.44,.40),pane.z)*slat;
                inner=mix(inner,cloth*(shine*.55+sunWhite(f)*lit*sunHere*max(dot(N,f.sun.xyz),0.)*.5+mix(float3(1.,.78,.52),float3(.95,.97,1.),step(.42,hash32(float2(rid,seed*3.7+1.3)).z))*on*mix(.018,.024,night)*(.55+.8*saturate((p.y-y0)/(y1-y0)))),hang);
            }
            Skin g=plainSkin(float3(0.),gn,.03);
            g.f0=s4.w;g.sun=lit;g.ao=mix(sky,1.,.55);
            g.emit=open?inner*.7:inner*mix(s5.rgb,float3(1.),curtain?.08:.35)*(1.-F)*(shop?1.25:1.);
            if(open){g.f0=0.;g.rough=1.;}
            Skin b=plainSkin(s6.rgb*s6.rgb,N,.42);b.sun=lit;b.ao=.85;
            c=blendSkin(g,b,open?0.:frame);
        }
        out=blendSkin(w,c,inside);
    }
    if(curtain&&!atGround&&!blank){
        // Mullion caps run the full height of the wall.
        float cap=edgeAA(frameW*.5-min(cx,bay-cx),px.x)*saturate(1.3-px.x);
        Skin b=plainSkin(s6.rgb*s6.rgb,N,.35);b.f0=.12;
        out=blendSkin(out,b,cap);
    }
    if(finHit>.01){
        float3 fn=(cx-ray.x*.42<0.?1.:-1.)*T;
        Skin b=plainSkin(s6.rgb*s6.rgb,fn,.4);b.f0=.08;
        out=blendSkin(out,b,finHit);
    }
    // Far away a pixel holds several windows: settle on their average instead of a moire. Groups of rooms
    // that still fill a few pixels keep their own lights and blinds, or towers would turn into plain boxes.
    float across=px.x/bay,upward=px.y/floorH,blurX=smoothstep(.26,.72,across),blurY=smoothstep(.34,.80,upward),blurry=max(blurX,blurY);
    if(blurry>.01&&!blank&&!atGround){
        float share=(wide?1.:s0.z)*mix(ay,s1.y-s1.x,blurY);
        float F=s4.w+(1.-s4.w)*pow5(1.-saturate(dot(N,V)));
        float cells=curtain||ribbon?max(1.f,round(3.6/bay)):1.,ri=floor(bi/cells);
        float lod=max(log2(max(across/cells,upward)*2.4),0.f),size=exp2(floor(lod));
        float often=(evening*1.9+.12*step(.5,s6.w))*s6.w*mix(1.,.72,night);
        float3 near_=roomGroup(float2(ri,fi),size,often,s5.w,seed,N),group=mix(near_,roomGroup(float2(ri,fi),size*2.,often,s5.w,seed,N),fract(lod));
        Skin g=plainSkin(float3(0.),unit(N+T*(group.z-.5)*.03),.12);
        g.f0=s4.w;g.ao=mix(sky,1.,.55);
        g.emit=(irradiance(N,f)*sky*(.10*s5.rgb+float3(.31,.30,.27)*(curtain?mix(s5.rgb,float3(1.),.08):float3(1.))*group.y)+mix(float3(1.,.78,.52),float3(.95,.97,1.),step(.42,group.z))*group.x*.62*mix(.014,.021,night))*(1.-F);
        Skin b=w;b.normal=N;
        out=blendSkin(out,blendSkin(b,g,share),blurry);
    }
    return out;
}

// Ground cover classes of the 1 m map (streets/ground.py) to texture layers.
int coverLayer(int c,float n){
    if(c==1)return 2;
    if(c==2||c==3)return 5;
    if(c==4)return 6;
    if(c==5)return n>.80?6:7;
    if(c==6)return n>.72?5:8;
    if(c==7)return 9;
    if(c==8)return 0;
    if(c==9)return 10;
    if(c==10)return 11;
    if(c==11)return 1;
    if(c==12)return 9;
    if(c==13)return 21;
    if(c==14)return 10;
    return 1;
}
int coverAt(float2 cell,texture2d<float> cover){
    float2 size=float2(cover.get_width(),cover.get_height());
    return int(cover.read(uint2(clamp(cell,float2(0.),size-1.))).r*255.+.5)%32;
}
// The commonest of the four nearest cells.
int coverNear(float2 g,texture2d<float> cover){
    float2 c=floor(g),t=g-c;
    float4 w=float4((1.-t.x)*(1.-t.y),t.x*(1.-t.y),(1.-t.x)*t.y,t.x*t.y);
    int c0=coverAt(c,cover),c1=coverAt(c+float2(1.,0.),cover),c2=coverAt(c+float2(0.,1.),cover),c3=coverAt(c+1.,cover);
    int best=c0;float bw=w.x+(c1==c0?w.y:0.)+(c2==c0?w.z:0.)+(c3==c0?w.w:0.);
    float b1=w.y+(c2==c1?w.z:0.)+(c3==c1?w.w:0.);
    if(b1>bw){best=c1;bw=b1;}
    float b2=w.z+(c3==c2?w.w:0.);
    if(b2>bw){best=c2;bw=b2;}
    if(w.w>bw)best=c3;
    return best!=0?best:c0!=0?c0:c1!=0?c1:c2!=0?c2:c3!=0?c3:1;
}
bool laid(int c){return c==1||c==8||c==10||c==11;}
Skin earth(float3 P,float3 N,int data,constant Frame &f,texture2d_array<float> colour,texture2d_array<float> detail,
           texture2d<float> noises,texture2d<float> cover){
    float2 p=P.xz;
    int k=data%16;
    float turn=float(data/16)/256.*pi;
    float dist=distance(P,f.eye.xyz);
    float4 broad=noises.sample(tiled,p*.0041),fine=noises.sample(tiled,p*.061);
    // Along and across the nearest street.
    float2 q=float2(cos(turn)*p.x+sin(turn)*p.y,-sin(turn)*p.x+cos(turn)*p.y);
    Texel m;float3 mul=float3(1.);float f0=.04;
    if(k==1){
        m=scattered(0,p,colour,detail,noises);
        // Resurfaced panels, seams, tyre polish and old oil.
        float patchy=noises.sample(tiled,p*.0127).g;
        mul=float3(.80+.42*smoothstep(.3,.7,patchy))*(.9+.2*fine.r);
        float seam=abs(noises.sample(tiled,p*.011+.31).r-.5);
        mul*=mix(.72,1.,smoothstep(0.,.006,seam)*.6+.4);
        mul*=.92+.16*noises.sample(tiled,float2(q.x*.006,q.y*.41)).b;
    }else if(k==0){
        float2 g=p-.5-f.region.xy;
        float n=saturate((noises.sample(tiled,p*.019).r*.62+noises.sample(tiled,p*.083).g*.38-.5)*1.9+.5);
        // Lawn, bush and garden beds run into each other. Paving, car parks, decks and courts keep straight edges.
        int best=coverNear(g,cover),loose=coverNear(g+(noises.sample(tiled,p*.13).rg-.5)*1.7,cover);
        if(!laid(best)&&!laid(loose))best=loose;
        int l=coverLayer(best,n),other=l;
        float share=0.;
        if(best==3||best==5||best==12){
            // Lawns yellow gently where the soil is poor. Bare lots grow a few weeds.
            other=6;share=best==3?.75*smoothstep(.66,.98,n):best==5?.6*smoothstep(.55,.9,n):.45*smoothstep(.45,.9,n);
        }else if(best==2){
            // Private ground follows the town grid: lawns, courtyards and planted borders.
            float2 r=float2(.938*p.x-.346*p.y,.346*p.x+.938*p.y),lot=r/float2(17.,11.5);
            lot.x+=.37*floor(lot.y);
            float2 id=floor(lot),in_=fract(lot);
            float h=hash21(id+3.),edge=min(min(in_.x,1.-in_.x)*17.,min(in_.y,1.-in_.y)*11.5);
            l=h<.66?5:h<.86?1:8;other=6;share=l==5?.7*smoothstep(.45,.9,n+.25*hash21(id+11.)-.1):0.;
            if(l==5&&edge<.7+.8*fine.r&&hash21(id+27.)<.55){l=8;share=0.;}
        }
        if(best==15){other=l;m.c=float3(.02,.22,.30);m.d=float3(.5,.5,.06);f0=.03;}
        else if(l==2)m=layerAt(2,float2(.938*p.x-.346*p.y,.346*p.x+.938*p.y),colour,detail);
        else m=scattered(l,p,colour,detail,noises);
        if(share>.01&&other!=l){
            Texel o=scattered(other,p,colour,detail,noises);
            m.c=mix(m.c,o.c,share);m.d=mix(m.d,o.d,share);
        }
        if(best==11)mul=mix(float3(.30,.48,.50),float3(.72,.40,.30),step(.55,hash21(floor(p/60.))));
        if(l==5)m.c*=float3(1.07,.97,1.22); // watered couch grass, as in the photographs of the foreshore and Kings Park
        if(l==5||l==6)mul=mix(float3(.78,.84,.72),float3(1.16,1.08,.95),broad.g)*(.82+.36*fine.g);
        if(l==0)mul=float3(.86,.87,.89)*(.86+.28*fine.r);
        if(l==8)mul=float3(.80,.92,1.05); // bark mulch that the sun has greyed
    }else if(k==3||k==4){
        m=layerAt(3,q,colour,detail);
        if(k==3)mul=float3(1.05,1.,.95);
        mul*=.86+.28*broad.r;f0=.05;
    }else if(k==7){m=layerAt(2,q,colour,detail);mul=float3(1.02)*(.84+.3*broad.g);}
    else if(k==2){m=layerAt(1,p,colour,detail);float s=fract(q.x/.34);mul=float3(.72+.36*smoothstep(0.,.12,s)*smoothstep(1.,.9,s));}
    else if(k==5){m=scattered(22,p,colour,detail,noises);mul=float3(.84,1.42,1.75);} // faded by the sun
    else if(k==8){m=layerAt(23,p,colour,detail);mul=float3(1.45,1.46,1.44);f0=.06;}
    else if(k==6){m=scattered(0,p,colour,detail,noises);mul=float3(1.2,1.18,1.15);}
    else if(k==9){m=scattered(0,p,colour,detail,noises);mul=float3(2.35,1.50,.92);} // brown exposed aggregate
    else if(k==10){
        // London Court: smooth concrete, cut every three metres, with cracks that have been filled.
        m=scattered(1,p,colour,detail,noises);
        float px=fwidth(p.x)+fwidth(p.y),n=noises.sample(tiled,p*.037+(noises.sample(tiled,p*.21).rg-.5)*.030).r;
        float joint=min(abs(fract(q.x/3.02)-.5)*3.02,abs(q.y-.32));
        float slope=max(length(float2(dfdx(n),dfdy(n)))/max(px*.7f,1.e-4f),.02f),crack=abs(n-.52)/slope;
        float wear=noises.sample(tiled,float2(q.y*.23,q.x*.013)).g;
        mul=float3(.35,.36,.37)*(.80+.24*broad.g+.20*fine.r)*(.86+.28*wear);
        mul*=1.-.55*(1.-smoothstep(.004,.006+px,joint))*saturate(1.6-px*30.);
        mul*=1.+.34*(1.-smoothstep(.002,.004+px,crack))*saturate(1.4-px*60.)*smoothstep(.45,.62,noises.sample(tiled,p*.019+.3).b);
        m.d.z=mix(m.d.z,.42,.55+.35*wear);
    }else if(k==11){
        // Polished marble in bands of black and white across the passage.
        float x=q.x/.92,w=clamp(fwidth(x),1.e-3f,4.f),a=x-w*.5,b=x+w*.5;
        float pale=((.5*floor(b)+max(fract(b)-.5f,0.f))-(.5*floor(a)+max(fract(a)-.5f,0.f)))/w;
        float vein=noises.sample(tiled,p*.47+fine.rg*.2).r,cloud=noises.sample(tiled,p*1.9).g;
        float tile=min(abs(fract(q.y/.60)-.5)*.60,min(abs(fract(x*2.)-.5),.5)*.46);
        m.c=mix(float3(.018,.018,.021)+.05*smoothstep(.58,.70,vein),float3(.66,.65,.62)*(.82+.24*cloud)*(1.-.30*smoothstep(.60,.72,vein)),pale);
        m.c*=1.-.35*(1.-smoothstep(.002,.004+fwidth(q.y),tile))*saturate(1.3-fwidth(q.y)*40.);
        // Every slab lies a little differently and none is quite flat, so the mirrored street breaks up from slab to slab.
        float2 slab=float2(floor(q.y/.60),floor(x*2.)),lie=float2(hash21(slab),hash21(slab+17.3))-.5;
        float2 ripple=noises.sample(tiled,p*.83).rg-.5,polish=(noises.sample(tiled,p*11.).rg-.5)*saturate(1.3-dist*.08);
        m.d=float3(.5+lie*.012+ripple*.014+polish*.022,.15+.08*cloud);f0=.042;
    }
    else{m=scattered(9,p,colour,detail,noises);mul=float3(.86,.78,.68);}
    float2 b=(m.d.xy*2.-1.)*saturate(1.5-dist*.022);
    Skin s=plainSkin(m.c*mul,unit(N+float3(b.x,0.,-b.y)),clamp(m.d.z,.05,1.));
    s.f0=f0;
    return s;
}
Skin kerb(float3 P,float3 N,float2 uv,int data,texture2d_array<float> colour,texture2d_array<float> detail,texture2d<float> noises){
    int e=data/4,row=data%4;
    float2 p=P.xz;
    Texel m;float3 mul=float3(1.);
    if(e==0){
        m=layerAt(1,uv,colour,detail);
        mul=float3(1.06,1.05,1.02)*(.86+.3*noises.sample(tiled,p*.061).r);
        if(row==0)mul*=.72+.28*smoothstep(0.,.1,uv.y);
        mul*=mix(.55,1.,smoothstep(0.,.006,abs(fract(uv.x/2.4)-.5)*2.4)); // cast joints
    }else if(e==1)m=layerAt(6,p,colour,detail);
    else{m=scattered(9,p,colour,detail,noises);mul=mix(float3(.52,.49,.43),float3(1.),smoothstep(0.,.35,P.y));}
    return plainSkin(m.c*mul,N,m.d.z);
}
// Painted solids: street furniture, vehicles, roofs. The code holds a texture layer and a finish.
// Panes set in lead: diamonds, upright panes or a stained window. c is what hangs behind them, uv the place in metres.
Skin leaded(float3 P,float3 N,float2 uv,int pattern,float3 c,float night){
    float2 size=pattern==0?float2(.112,.172):float2(.15,.21);
    float2 q=pattern==0?float2(uv.x/size.x+uv.y/size.y,uv.x/size.x-uv.y/size.y):uv/size;
    float2 slope=pattern==0?float2(length(1./size)):1./size;
    float2 px=float2(length(float2(dfdx(q.x),dfdy(q.x))),length(float2(dfdx(q.y),dfdy(q.y))));
    // Coverage of the lead within a pixel, and its share of the whole from afar.
    float2 lead=float2(.0042)*slope,off=abs(fract(q+.5)-.5);
    float2 line=mix(1.-smoothstep(lead-px*.5,lead+px*.5,off),2.*lead,smoothstep(.35,.9,px));
    float bars=1.-(1.-line.x)*(1.-line.y),sharp=1.-smoothstep(.35,.9,max(px.x,px.y));
    float3 h=hash32(floor(q)+floor(P.xz*.11)*7.3);
    float3 T=unit(cross(float3(0.,1.,.001),N));
    Skin s=plainSkin(c*(.82+.30*h.z)*mix(float3(1.),float3(.93,1.,.90),h.x),N,.03);
    if(pattern==2){
        float3 dye=h.x<.70?float3(.17,.15,.075):h.x<.86?float3(.13,.085,.04):h.x<.94?float3(.05,.08,.13):h.x<.97?float3(.16,.035,.03):float3(.08,.11,.05);
        s.albedo=c*dye*(.7+.6*h.y);
    }
    s.f0=.055;s.normal=unit(N+(T*(h.x-.5)+float3(0.,h.y-.5,0.))*.055*sharp);
    s.emit=(pattern==2?s.albedo*3.:s.albedo)*float3(1.,.66,.34)*night*.9;
    s.albedo=mix(s.albedo,float3(.035),bars);s.f0=mix(s.f0,.04,bars);s.rough=mix(.03,.5,bars*sharp);s.emit*=1.-bars;
    return s;
}
// Striped cotton. Between two stripes narrower than a pixel lies their average.
Skin awning(float3 N,float2 uv,float night,texture2d<float> noises){
    float x=uv.x/.168,w=clamp(fwidth(x),1.e-3f,4.f),a=x-w*.5,b=x+w*.5;
    float pale=((.5*floor(b)+max(fract(b)-.5f,0.f))-(.5*floor(a)+max(fract(a)-.5f,0.f)))/w;
    float worn=noises.sample(tiled,uv*.21).r;
    Skin s=plainSkin(mix(float3(.030,.046,.125),float3(.76,.745,.70),pale)*(.84+.26*worn),N,.88);
    s.normal=unit(N+unit(cross(float3(0.,1.,.001),N))*(noises.sample(tiled,uv*float2(.55,.12)).g-.5)*.35);
    return s;
}
Skin solid(float3 P,float3 N,float2 uv,int data,float3 tint,constant Frame &f,texture2d_array<float> colour,
           texture2d_array<float> detail,texture2d<float> noises){
    int layer=data%32,finish=data/32;
    float3 c=tint*tint;float night=f.live.x<.5?f.forward.w:f.beam.w;
    if(finish==14)return leaded(P,N,uv,layer,c,night);
    if(finish==15)return awning(N,uv,night,noises);
    Skin s=plainSkin(c,N,.82);
    if(layer<28){
        Texel m;
        if(layer==20){
            // Membrane roofs from the air: the picture gives way to its average, so it never shows a grid, and
            // ponding and patches of a size that suits the roof take over.
            m=scattered(20,uv,colour,detail,noises);
            float far=smoothstep(25.,110.,distance(P,f.eye.xyz)),wet=noises.sample(tiled,uv*.021).r,old=noises.sample(tiled,uv*.0073+.37).g;
            m.c=mix(m.c,colour.sample(tiled,uv/layerMetres[20],uint(20),level(8.)).rgb,far*.8)*(.72+.38*smoothstep(.30,.62,wet))*(.86+.28*old);
        }else m=layerAt(layer,uv,colour,detail);
        if(layer==12)m.c=fired(m.c);
        // The tile picture is red clay. Slate and concrete tiles, painted bluer than red, take only its pattern.
        if(layer==19)m.c=mix(m.c,float3(dot(m.c,float3(.30,.45,.25))),tint.b>tint.r*1.02?1.:.24);
        s.albedo=c*m.c*1.62;s.rough=m.d.z; // a tint of .78 leaves the texture as it is
        float3 T=unit(cross(float3(0.,1.,.001),N)),B=cross(N,T);
        float2 b=(m.d.xy*2.-1.)*saturate(1.5-distance(P,f.eye.xyz)*.02);
        s.normal=unit(N+T*b.x+B*b.y);
    }else s.albedo*=.92+.16*noises.sample(tiled,P.xz*.05+P.y*.07).r;
    if(finish==1)s.rough=min(s.rough,.42f);
    else if(finish==2){s.rough=.38;s.f0=-.85;}
    else if(finish==3){s.rough=.10;s.f0=-1.;}
    else if(finish==4){s.rough=.03;s.f0=.08;s.albedo*=.25;}
    else if(finish==5)s.emit=c*mix(.55,9.,night);
    else if(finish==6)s.rough=.7;
    else if(finish==17){s.rough=.86;s.f0=.018;} // rubber swallows light
    else if(finish==16){s.emit=s.albedo*mix(.34,.42,night);s.albedo=float3(0.);s.rough=.03;s.f0=.055;} // seen through a shop window
    else if(finish==8){s.emit=c*mix(1.3,1.,night);s.albedo=float3(.02);s.rough=.2;}
    else if(finish==10||finish==12){s.emit=c*1.3*(finish==12?f.boreLight.y:1.);s.albedo=float3(.02);} // tubes of the tunnel
    else if(finish==13){s.emit=c*.26;s.albedo=float3(.02);s.rough=.25;} // its signs
    else if(finish==11){
        // Its walls: ribbed enamel with a joint every 1.2 m, grimy towards the road. uv holds metres along and up.
        float px=fwidth(uv.x),rib=sin(uv.x*62.83)*saturate(1.25-px*22.);
        float joint=(1.-smoothstep(.005,.011+px,abs(fract(uv.x/1.2+.5)-.5)*1.2))*saturate(1.3-px*3.);
        float wash=noises.sample(tiled,float2(uv.x*.31,uv.y*.021)).g,film=noises.sample(tiled,uv*float2(.043,.17)).r;
        float grime=saturate(exp(-max(uv.y-.95,0.)*1.5)*.75+.22*exp((uv.y-4.05)*3.));
        s.normal=unit(N+unit(cross(float3(0.,1.,.001),N))*rib*.38);
        s.albedo=c*(.80+.26*wash)*(1.-.50*grime*(.55+.9*film))*(1.-.72*joint);
        s.rough=.30+.22*film+.2*grime;s.f0=.05;s.ao=1.-.3*joint;
    }
    else if(finish==9){
        // Clear-coated paint. uv holds the place along the body and the height above the road.
        float dust=exp(-max(uv.y-.25,0.)*4.5)*(.25+.5*noises.sample(tiled,uv*.31).r);
        s.albedo=mix(c,float3(.20,.17,.13),dust*.45);s.f0=.045;s.rough=.055+.30*dust;
    }
    return s;
}
// Light for the street materials -----------------------------------------------------------------
float3 beamLobe(float3 L,float3 radiance,float3 n,float3 v,float3 diffuseColour,float3 f0,float rough){
    float nl=dot(n,L);
    if(nl<=0.)return float3(0.);
    float3 h=unit(L+v);
    float nh=saturate(dot(n,h)),nv=max(dot(n,v),1.e-3f),vh=saturate(dot(v,h));
    float a=max(rough*rough,.0025f),a2=a*a,d=nh*nh*(a2-1.)+1.;
    float D=a2/(pi*d*d),G=.5/(nl*sqrt(nv*nv*(1.-a2)+a2)+nv*sqrt(nl*nl*(1.-a2)+a2));
    float3 F=f0+(1.-f0)*pow5(1.-vh);
    return (diffuseColour*(1.-F)/pi+min(D*G,260.f)*F)*radiance*nl;
}
// Kinds of surface on people that take light in their own way. Their clothes are kind 60.
constant int Flesh=64,Hair=65,Eye=66;
constant int Shown=67; // goods behind a shop window, which mirrors the street
// Bare skin: light spreads under it before it leaves, red the farthest, which softens the edge of the shade.
// A sheen of oil lies over a duller surface.
float3 fleshLobe(float3 L,float3 radiance,float3 n,float3 v,float3 flat_,float3 f0,float rough){
    float nl=dot(n,L);
    float3 reach=float3(.17,.075,.045),soft=.5*(nl+sqrt(nl*nl+reach*reach));
    return flat_/pi*(1.-f0)*radiance*soft+beamLobe(L,radiance,n,v,float3(0.),f0,rough)*.8+beamLobe(L,radiance,n,v,float3(0.),f0,rough*.72)*.2;
}
// Hair: cylinders side by side. Light glances off their skin, a second time through them with their own colour,
// and shines through loose ends against the sun. strand runs along them, longer where they are brighter.
float3 hairLobe(float3 L,float3 radiance,float3 n,float3 strand,float3 v,float3 flat_,float rough){
    float bright=length(strand)*(1.-smoothstep(.42,.70,rough));
    float3 t=unit(strand);
    float nl=dot(n,L),tl=dot(t,L),tv=dot(t,v),side=sqrt(saturate(1.-tl*tl));
    float3 h=unit(L+v),body=flat_/pi*mix(.9,side,.3)*saturate((nl+.28)/1.28);
    float a=dot(unit(t+n*.09),h),b=dot(unit(t-n*.14),h),facing=smoothstep(-.15,.35,nl);
    float first=pow(saturate(1.-a*a),40.),second=pow(saturate(1.-b*b),14.);
    // Seen from the side of the sun a strand is brighter than against it.
    float round_=.5+.5*clamp((dot(L,v)-tl*tv)/max(side*sqrt(saturate(1.-tv*tv)),.05f),-1.f,1.f);
    float through=pow4(saturate(-dot(L,v)))*saturate(1.-abs(nl));
    return radiance*(body+(float3(.0075*first*sqrt(round_))+sqrt(flat_)*(.022*second*round_))*facing*bright+flat_*.20*through);
}
// Single strands: grain smeared along the way they run. q is in pixels of the picture, wide the reach of a screen pixel there.
float strandGrain(texture2d<float> noises,float2 q,float2 run,float wide){
    float l=max(0.f,log2(wide/1.5f)),sum=0.;
    for(int i=-3;i<=3;i++)sum+=noises.sample(tiled,(q+run*(float(i)*4.2f))/384.,level(l)).b-.5;
    return clamp(sum*1.5f,-1.6f,1.6f);
}
// The down on cloth catches light at its edges.
float fuzz(float3 L,float3 n,float3 v){
    return .16/pi*pow4(1.-saturate(dot(n,v)))*saturate(dot(n,L)+.35);
}
// The gleam of a row of lamps: the point of it that lies nearest to the mirror direction stands for all of it.
float3 rowShine(Tube t,float3 n,float3 v,float3 light,float at,float back,float on,float3 f0,float rough){
    float3 a=float3(t.way.y,0.,-t.way.x)*(at-t.right)+float3(0.,5.08-t.up,0.),w=float3(t.way.x,0.,t.way.y),r=reflect(-v,n);
    float far=max(length(a),1.),towards=dot(r,a);
    float x=clamp(dot(r,w)*far*far/max(towards,.05f*far),-back,on);
    float3 l=unit(a+w*x);
    return beamLobe(l,light*pi*max(l.y,0.f)/far,n,v,float3(0.),f0,rough)*saturate(2.2*rough*rough);
}
float3 tubeShine(Tube t,float3 n,float3 v,constant Frame &f,float3 f0,float rough){
    Rows r=rowsOf(t,f);
    float3 c=rowShine(t,n,v,r.a,4.2,90.,90.,f0,rough);
    if(r.b.g>0.)c+=rowShine(t,n,v,r.b,8.8,60.,60.,f0,rough);
    if(r.c.r>0.)c+=rowShine(t,n,v,r.c,2.9,40.,40.,f0,rough)+rowShine(t,n,v,r.c,6.5,40.,40.,f0,rough)+rowShine(t,n,v,r.c,10.1,40.,40.,f0,rough);
    return c;
}
float3 envBRDF(float3 f0,float rough,float nv){
    float4 r=rough*float4(-1.,-.0275,-.572,.022)+float4(1.,.0425,1.04,-.04);
    float a=min(r.x*r.x,exp2(-9.28*nv))*r.x+r.y;
    return f0*(-1.04*a+r.z)+(1.04*a+r.w);
}
// Road paint: thermoplastic worn thin where tyres cross it.
Skin marking(float3 P,float3 N,float2 uv,float worn,float3 tint,texture2d_array<float> colour,texture2d_array<float> detail,
             texture2d<float> noises){
    Texel m=scattered(0,P.xz,colour,detail,noises);
    float n=noises.sample(tiled,P.xz*.47).r*.6+noises.sample(tiled,P.xz*3.1).g*.4;
    float keep=smoothstep(worn-.12,worn+.16,n+m.d.z*.15);
    float3 c=mix(m.c*.9,tint*tint*(.80+.35*m.c.g/.10*.35),keep);
    return plainSkin(c,N,mix(m.d.z,.55,keep));
}
// Signal lanterns: LED discs, arrows and the walking and standing figures.
Skin lens(float3 N,float2 uv,int data,constant float *state,constant Frame &f){
    int aspect=data%16;float now=state[data/16];
    float r=length(uv);
    float3 colour=float3(1.,.035,.02);bool on;float shape=1.-smoothstep(.93,1.,r);
    if(aspect<3){
        on=int(now+.5)==2-aspect;
        colour=aspect==0?float3(1.,.035,.02):aspect==1?float3(1.,.42,.02):float3(.02,.95,.42);
    }else if(aspect<6){
        // A right-turn arrow, drawn as a shaft and a head.
        int k=aspect-3;
        on=now<2.5&&int(now+.5)==2-k;
        colour=k==0?float3(1.,.035,.02):k==1?float3(1.,.42,.02):float3(.02,.95,.42);
        float2 q=float2(-uv.x,uv.y); // the lens faces the driver
        float shaft=step(abs(q.y),.13)*step(-.62,q.x)*step(q.x,.15);
        float head=step(abs(q.y),.52-(q.x-.10)*.9)*step(.10,q.x)*step(q.x,.68);
        shape*=max(shaft,head);
    }else{
        bool go=aspect==7;
        on=go?now<.5:now>.5&&(now>1.5||fract(f.eye.w*1.1)<.55);
        colour=go?float3(.02,.95,.42):float3(1.,.035,.02);
        float2 q=float2(-uv.x,uv.y);
        float body=step(abs(q.x),.17)*step(-.12,q.y)*step(q.y,.42),face=1.-step(.15,length(q-float2(0.,.62)));
        float spread=go?.34:.12;
        float leg=step(-.82,q.y)*step(q.y,-.08)*step(abs(abs(q.x)-(.07-(q.y+.08)*spread)),.075);
        float arm=go?step(abs(q.y-(.24-abs(q.x)*.7)),.07)*step(abs(q.x),.46):step(abs(abs(q.x)-.25),.06)*step(-.08,q.y)*step(q.y,.40);
        shape=max(max(body,face),max(leg,arm));
    }
    float night=f.live.x<.5?f.forward.w:f.beam.w;
    // Individual LEDs show from close up.
    float2 g=fract(uv*8.)-.5;float led=.72+.5*smoothstep(.42,.18,length(g));
    Skin s=plainSkin(float3(.012)+colour*.02,N,.25);
    if(on)s.emit=colour*shape*led*mix(6.5,1.5,night);
    return s;
}
// Letters from the atlas. The code sets how strongly the sign is lit from inside.
Skin lettering(float3 N,float2 uv,float glow,float3 tint,constant Frame &f,texture2d<float> letters){
    constexpr sampler soft(coord::normalized,address::clamp_to_edge,filter::linear,mip_filter::linear);
    float a=letters.sample(soft,uv).r;
    if(glow<-50.)return plainSkin(tint*tint,N,.35); // the hands of a clock are whole
    if(a<.5)pierce();
    float night=f.live.x<.5?f.forward.w:f.beam.w;
    Skin s=plainSkin(tint*tint,N,.5);
    s.emit=tint*tint*(glow<0.?-glow:glow>=2.?mix(3.2,1.5,night)*(glow-1.):glow*night*1.2); // below zero: lit day and night
    return s;
}
// The dome seen directly: clear sky, thin summer cloud, the sun's disc, moon and stars.
float cloudField(float2 p,texture2d<float> noises){
    float a=0.,w=.5;
    for(int i=0;i<5;i++){a+=w*noises.sample(tiled,p,level(0.)).r;p=float2(1.62*p.x-1.18*p.y,1.18*p.x+1.62*p.y)+.13;w*=.52;}
    return a;
}
float3 dome(float3 v,constant Frame &f,texture2d<float> table,texture2d<float> noises){
    float3 d=unit(float3(v.x,max(v.y,-.01f),v.z));
    float3 c=skyRadiance(d,f,table);
    float mu=dot(d,f.sun.xyz),cloud=f.live.w,t=f.eye.w;
    if(d.y>.012&&cloud>0.){
        float2 q=d.xz/(d.y+.06),wind=float2(.00009,.00005)*t,lq=d.xz/(d.y+.025);
        float streak=cloudField(q*float2(.030,.075)+wind+.1*noises.sample(tiled,q*.02,level(0.)).g,noises);
        float high=smoothstep(.60-.18*cloud,1.02,streak)*.55*cloud;
        float body=cloudField(lq*.026+wind*2.6,noises),lee=cloudField(lq*.026+wind*2.6+f.sun.xz*.012,noises);
        float low=smoothstep(.62-.20*cloud,.78-.12*cloud,body)*cloud,relief=saturate((body-lee)*5.+.62),gate=smoothstep(.02,.16,d.y);
        float3 lit=f.beam.rgb*(.055+.16*pow(saturate(mu*.5+.5),6.))+irradiance(float3(0.,1.,0.),f)*.62;
        c=mix(c,lit*1.35,high*gate);
        c=mix(c,lit*mix(.62,1.75,relief),low*gate*.92);
    }
    c+=f.beam.rgb*(smoothstep(.999958,.999975,mu)*smoothstep(-.012,.004,d.y)*60.+pow(saturate(mu),900.)*.55+pow(saturate(mu),90.)*.035);
    float night=f.beam.w;
    if(night>.05){
        c+=float3(.95,.93,.86)*smoothstep(.99995,.99997,dot(d,f.moon.xyz))*.55*night;
        // One star at most in a cell of the sky, about a pixel wide.
        float3 g=floor(d*210.),h=hash32(g.xy+g.z*17.);
        float away=length(d-unit(g+.5))*210.;
        c+=step(.9945,h.x)*pow(h.y,5.)*exp(-away*away*16.)*smoothstep(.05,.5,d.y)*.11*night*mix(float3(.8,.9,1.),float3(1.,.85,.7),h.z);
    }
    return c;
}
// A photographic curve with a firm toe and a soft shoulder (after Hajime Uchimura, 2017).
float3 film(float3 x){
    const float P=1.,a=1.,m=.20,l=.40,c=1.10;
    float l0=(P-m)*l/a,S0=m+l0,S1=m+a*l0,C2=a*P/(P-S1);
    float3 w0=1.-smoothstep(float3(0.),float3(m),x),w2=step(float3(m+l0),x),w1=1.-w0-w2;
    return m*pow(x/m,float3(c))*w0+(m+a*(x-m))*w1+(P-(P-S1)*exp(-C2*(x-S0)/P))*w2;
}

// Darkness under the nearest vehicles, where the sky cannot reach.
float underCars(float3 p,constant Frame &f){
    float open=1.;
    for(int i=0;i<int(f.driveInfo.y);++i){
        float4 car=f.cars[i],size=f.bulk[i];
        if(abs(p.y-size.w)>1.2)continue;
        float2 d=p.xz-car.xy,q=abs(float2(dot(d,car.zw),dot(d,float2(-car.w,car.z))));
        open*=.10+.90*smoothstep(0.,.85,length(max(q-size.xy+float2(.14,.26),0.)));
    }
    return open;
}
// Street lights from the map made at launch, the city's glow, and the beams of nearby vehicles.
float3 afterDark(float3 p,float3 n,float3 d,float3 flat_,float3 f0,float rough,float shade,constant Frame &f,texture2d<float> lampMap,
                 texture2d<float> noises,float within){
    float night=f.beam.w;
    if(night<=.01)return float3(0.);
    float3 light=float3(0.),sum=float3(0.);
    float2 uv=(p.xz+n.xz*1.2-f.region.xy)*f.region.zw;
    if(all(uv>0.)&&all(uv<1.)&&within<.5){
        float e=lampMap.sample(smoothClamp,uv,level(0.)).r*2.;
        // Newer LED lamps in the centre, older sodium ones in the suburbs.
        float old=smoothstep(.42,.62,noises.sample(tiled,p.xz*.0011,level(0.)).r);
        float3 tint=mix(float3(1.,.86,.68),float3(1.,.62,.30),old);
        float high=exp(-max(0.,p.y-f.eye.y+1.)*.055);
        light=tint*(e*e*high*(max(n.y,0.)*.85+.15+.42*(1.-abs(n.y))));
    }
    for(int i=0;i<int(f.instruments.z);++i){
        float4 car=f.cars[i],size=f.bulk[i];
        float2 axis=float2(car.w,-car.z);
        float3 from=float3(car.x+axis.x*size.y,size.w+.68,car.y+axis.y*size.y),v=p-from;
        float ahead=dot(v.xz,axis);
        if(ahead<.2||ahead>48.)continue;
        float across=dot(v.xz,float2(axis.y,-axis.x)),r2=dot(v,v);
        // Low beam: wide and flat, dipped below the horizon, a little to the left.
        float side=(across/ahead-.04)/.34,rise=v.y/ahead;
        float beam=exp(-side*side)*(1.-smoothstep(-.012,.035,rise))*(1.-smoothstep(30.,48.,ahead));
        float3 l=-v*rsqrt(max(r2,1.e-3f));
        light+=float3(1.,.95,.86)*(26.*beam*max(dot(n,l)*.92+.08,0.)/(2.2+r2));
        // Wet-looking gleam towards the viewer.
        sum+=float3(1.,.95,.86)*beam*pow(saturate(dot(reflect(d,n),l)),18.)*(1.-rough)*2.2/(1.+ahead*.25);
    }
    return (flat_*light*(.35+.65*shade)/pi*1.15+f0*sum*.6)*night*.80;
}
// Vehicles --------------------------------------------------------------------------------------
// A wheel that turns faster than the eye can follow: spokes and gaps run together into a disc. q is the place on it in
// radii, up and to the rear. how holds its speed, the shade of its steel (or -2 for spokes in front, -1 behind) and its
// radius.
Skin spinning(Skin s,float2 q,float3 how){
    float r=length(q),blur=smoothstep(5.,24.,how.x);
    if(blur<=0.)return s;
    float3 disc;
    if(how.y>0.){
        // A steel rim with ten holes.
        float d=r-.475,holes=20.*sqrt(max(.055*.055-d*d,0.))/(6.283*.475);
        if(holes<=0.)return s;
        disc=mix(float3(how.y),float3(.004),holes);
    }else{
        if(r<.172||r>.69)return s;
        float arms=.70-.57*saturate((r-.18)/.46); // the share of a turn that spokes take, less and less towards the rim
        float3 gap=mix(float3(.026,.027,.029),float3(.006),smoothstep(.49,.55,r));
        if(how.y<-1.5&&abs(q.x)<.156/how.z&&abs(q.y*how.z-.154)<.043)gap=float3(.24,.005,.002); // the brake caliper
        // The edges of the spokes face up and down the turn, so the disc shines most above and below its middle.
        disc=mix(gap,float3(.28,.30,.32)*(.50+1.05*sq(q.x/r)),arms);
    }
    s.albedo=mix(s.albedo,disc,blur);s.rough=mix(s.rough,.36,blur);
    if(blur>.3)s.f0=-.85;
    return s;
}
// One vehicle, as street::Actor in street_vehicles.hpp lays it out.
struct Actor {float4 place,turn,paint,accent,spin,drop,open,was,wasTurn,rate,dentAt[4],dentBy[4];};
// Wheel centres with their radius; hinges of the right and left door. The second numbers of the hinges say how far out the
// faces of the spokes stand, or 0 for steel wheels, and the shade of their steel.
struct Rig {float4 hub[4],hinge[2];};
struct Posed {float3 p,n,before;};
float3 turned(float4 q,float3 v){float3 t=2.*cross(q.xyz,v);return v+q.w*t+cross(q.xyz,t);}
// Move the vertex with its part, dent it, then place the whole vehicle in the world.
Posed actorPose(Vertex a,device const Actor &o,constant Rig &rig){
    float3 p=a.p.xyz,n=a.n.xyz;
    int part=int(a.uv.z+.5);
    if(part==0||part==7||part==8||part>=20){
        for(int i=0;i<4;i++){
            float4 at=o.dentAt[i];
            float3 d=p-at.xyz;
            float r=dot(d,d)/max(at.w*at.w,1.e-4f);
            if(at.w<=0.||r>=1.)continue;
            float w=sq(1.-r),phase=dot(d,float3(23.,31.,19.)),cross_=dot(d,float3(-37.,17.,29.));
            float fold=1.+.16*sin(phase)+.10*sin(cross_);
            float3 by=o.dentBy[i].xyz;
            float along=dot(by,n);
            // Slope of the dented surface: the bowl plus the creases across it.
            float3 g=along*(-4.*(1.-r)/max(at.w*at.w,1.e-4f)*d*fold+w*(.16*cos(phase)*float3(23.,31.,19.)+.10*cos(cross_)*float3(-37.,17.,29.))*.6);
            p+=by*w*fold;
            n=unit(n-(g-n*dot(g,n)));
        }
    }else if(part<=6){
        int k=part<=4?part-1:part-5;
        float4 h=rig.hub[k];
        float3 q=p-h.xyz;
        if(part<=4){
            float t=o.spin[k],s=sin(t),c=cos(t);
            q=float3(q.x,q.y*c+q.z*s,q.z*c-q.y*s);n=float3(n.x,n.y*c+n.z*s,n.z*c-n.y*s);
            // Spokes that run together into a disc, see spinning(), lie in one plane.
            float far=length(q.yz)/h.w,out=sign(h.x)*q.x,face=rig.hinge[0].y-abs(h.x);
            if(rig.hinge[0].y>0.&&far>.172&&far<.69&&out>face-.06)q.x=sign(h.x)*mix(out,face,smoothstep(12.,24.,o.rate[k]));
        }
        if(k<2){
            float s=sin(o.place.w),c=cos(o.place.w);
            q=float3(q.x*c-q.z*s,q.y,q.x*s+q.z*c);n=float3(n.x*c-n.z*s,n.y,n.x*s+n.z*c);
        }
        p=h.xyz+q+float3(0.,o.drop[k],0.);
    }else if(part>=9&&part<=12){
        // Bus door leaves slide out, then along the side.
        int door=(part-9)/2;
        float t=o.open[2+door];
        p.x-=.085*min(1.f,t*4.);
        p.z+=((part-9)%2==0?-.56:.56)*smoothstep(.15,1.,t);
    }else if(part==14&&o.open.x+o.open.y>0.)p.y=min(p.y,.27f);
    if(part==7&&a.p.w==58.)p.y=min(p.y,mix(1.42f,.80f,o.open.z)); // the driver's window, let down
    if(part==7||part==8){
        float4 h=rig.hinge[part-7];
        float t=o.open[part-7]*1.12*h.w,s=sin(t),c=cos(t);
        float3 q=p-h.xyz;
        p=h.xyz+float3(q.x*c+q.z*s,q.y,q.z*c-q.x*s);
        n=float3(n.x*c+n.z*s,n.y,n.z*c-n.x*s);
    }
    Posed r;r.p=o.place.xyz+turned(o.turn,p);r.n=turned(o.turn,n);r.before=o.was.xyz+turned(o.wasTurn,p);return r;
}
vertex float4 actorLight(uint i [[vertex_id]],uint k [[instance_id]],device const Vertex *v [[buffer(0)]],
                         device const Actor *actors [[buffer(1)]],constant Frame &f [[buffer(2)]],constant Rig &rig [[buffer(3)]]){
    if(v[i].p.w==58.&&(int(actors[k].paint.w+.5)&128)!=0)return float4(0.); // the sun shines into the bus that is ridden
    return float4(sunCoord(actorPose(v[i],actors[k],rig).p,f),1);
}
vertex float4 actorNear(uint i [[vertex_id]],uint k [[instance_id]],device const Vertex *v [[buffer(0)]],
                        device const Actor *actors [[buffer(1)]],constant Frame &f [[buffer(2)]],constant Rig &rig [[buffer(3)]]){
    if(v[i].p.w==58.&&(int(actors[k].paint.w+.5)&128)!=0)return float4(0.);
    return float4(nearSun(actorPose(v[i],actors[k],rig).p,f),1);
}
vertex Interpolants actorVertex(uint i [[vertex_id]],uint k [[instance_id]],device const Vertex *verts [[buffer(0)]],
                                device const Actor *actors [[buffer(1)]],constant Frame &f [[buffer(2)]],constant Rig &rig [[buffer(3)]]){
    Vertex a=verts[i];
    Posed w=actorPose(a,actors[k],rig);
    float3 d=w.p-f.eye.xyz;
    float z=dot(d,f.forward.xyz);
    float2 screen=float2(dot(d,f.right.xyz),dot(d,f.up.xyz)/f.up.w)/f.right.w;
    screen+=z*float2(2,-2)*f.viewport.zw/f.viewport.xy;
    Interpolants o;
    o.pos=float4(screen,nearPlane(f),z);
    o.world=w.p;o.before=w.before;o.normal=float4(w.n,a.n.w);
    o.uv=a.uv.xy;o.kind=a.p.w;o.code=a.n.w;o.wall=float4(0.);
    float4 paint=actors[k].paint,accent=actors[k].accent;
    int kind=int(a.p.w+.5),flags=int(paint.w+.5);
    if(kind==58&&(flags&128)!=0)o.pos=float4(0.,0.,0.,-1.); // clear glass for whoever is on board
    float3 tint=a.c.xyz;
    if(kind==51){
        int which=int(a.c.w+.5);
        if(which==1)tint*=paint.xyz;
        else if(which==2)tint*=accent.xyz;
        int part=int(a.uv.z+.5);
        if((flags&128)!=0&&part==13)o.wall=float4(-1000.,a.p.y,0.,0.); // inside a bus, at this height over the road
        if(part>=1&&part<=6){
            // The place on the wheel in radii, up and to the rear, and how fast it turns.
            int w=part<=4?part-1:part-5;
            float4 h=rig.hub[w];
            float t=part<=4?actors[k].spin[w]:0.,s=sin(t),c=cos(t);
            float2 q=(a.p.yz-h.yz)/h.w;
            o.uv=float2(q.x*c+q.y*s,q.y*c-q.x*s);
            o.wall=float4(-2000.,actors[k].rate[w],rig.hinge[0].y>0.?(w<2?-2.:-1.):h.w<.44||w>1?rig.hinge[1].y:.21,h.w);
        }
    }
    o.albedo=float4(tint,a.c.w);
    if(kind==58){
        // Glass carries the eye ray in the vehicle's own frame, to look into the cabin.
        float4 q=actors[k].turn;
        o.albedo=float4(turned(float4(-q.xyz,q.w),d),a.c.w);
        o.wall=float4(a.n.w,accent.w,float(flags),a.c.x);
    }else if(kind==59){
        int lamp=int(a.n.w+.5);
        bool on=(flags&1)!=0,brake=(flags&2)!=0;
        float lit=0.;
        if(lamp==1)lit=on?3.:.10;
        else if(lamp==2)lit=brake?1.6:on?.45:0.;
        else if(lamp==8)lit=brake?1.6:0.;
        else if(lamp==7)lit=(flags&16)!=0?1.2:0.;
        else if(lamp==9)lit=(flags&64)!=0?1.:0.;
        else{
            bool blink=((lamp==3||lamp==5)&&(flags&4)!=0)||((lamp==4||lamp==6)&&(flags&8)!=0);
            if(blink){tint=float3(1.,.62,.08);lit=2.2;}
            else lit=lamp>=5?(on?.35:0.):(on?.5:(flags&32)!=0?.22:0.);
        }
        if(lamp==7&&lit>0.)tint=float3(1.);
        o.albedo.xyz=tint;o.code=lit;
    }else if(kind==57&&a.uv.z>19.5){
        // Number plate: one digit, three letters, three digits.
        int n=int(a.uv.z+.5)-20;
        float h=hash21(float2(accent.w*977.+3.,float(n)*7.3+1.));
        int c=n==0?49:n<4?65+min(25,int(h*26.)):48+min(9,int(h*10.));
        int cell=c-32;
        o.uv=(float2(float(cell%16),float(cell/16))+a.uv.xy)/16.;
    }
    return o;
}
// Trees -------------------------------------------------------------------------------------------
struct Tree {float4 at,look;}; // street_trees.hpp: foot and size; turn, tone, fade, model with its season
struct Grown {float3 p,n;};
Grown treePose(Vertex a,Tree t,float3 local,float time){
    float s=sin(t.look.x),c=cos(t.look.x);
    float3 q=local*t.at.w;
    Grown g;
    g.p=t.at.xyz+float3(q.x*c-q.z*s,q.y,q.x*s+q.z*c);
    g.n=float3(a.n.x*c-a.n.z*s,a.n.y,a.n.x*s+a.n.z*c);
    if(a.p.w>54.5&&a.p.w<55.5&&a.uv.w<1.5){
        // A light sea breeze: whole boughs lean and every spray trembles.
        float gust=.5+.5*sin(time*.41+t.at.x*.021+t.at.z*.017);
        float lean=sin(time*1.27+t.look.x*3.+q.y*.31)*.020*q.y*gust;
        float shiver=sin(time*5.3+dot(a.p.xyz,float3(4.1,2.7,3.3))+t.look.x*7.)*.022*(.4+gust)*a.uv.w;
        g.p+=float3(lean+shiver,shiver*.5,lean*.6-shiver*.7);
    }
    return g;
}
// Shadows skip the leaf cut-outs: smaller cards let the same share of light through.
float3 treeShade(Vertex a,Tree t,constant Frame &f){
    float3 local=a.p.w<55.5?a.p.xyz-a.c.xyz*.24:a.p.xyz;
    return treePose(a,t,local,f.eye.w).p;
}
vertex float4 treeLight(uint i [[vertex_id]],uint k [[instance_id]],device const Vertex *v [[buffer(0)]],
                        device const Tree *trees [[buffer(1)]],constant Frame &f [[buffer(2)]]){
    return float4(sunCoord(treeShade(v[i],trees[k],f),f),1);
}
// Close to the viewer every spray casts its own leaves, so light falls through a crown in flecks.
struct Spray {float4 pos [[position]];float2 uv;float layer,leaf;};
vertex Spray treeNear(uint i [[vertex_id]],uint k [[instance_id]],device const Vertex *v [[buffer(0)]],
                      device const Tree *trees [[buffer(1)]],constant Frame &f [[buffer(2)]]){
    Vertex a=v[i];Tree t=trees[k];
    Spray o;
    o.pos=float4(nearSun(treePose(a,t,a.p.xyz,f.eye.w).p,f),1);
    o.uv=a.uv.xy;o.layer=a.n.w;o.leaf=a.p.w<55.5?1.:0.;
    return o;
}
fragment void treeCut(Spray in [[stage_in]],texture2d_array<float> foliage [[texture(18)]]){
    constexpr sampler card(coord::normalized,address::clamp_to_edge,filter::linear,mip_filter::linear);
    if(in.leaf<.5)return;
    float2 px=dfdx(in.uv*512.),py=dfdy(in.uv*512.);
    float cover=foliage.sample(card,in.uv,uint(in.layer+.5)).a*(1.+.22*max(0.f,.5f*log2(max(dot(px,px),dot(py,py)))));
    if(cover<.5)discard_fragment();
}
vertex Interpolants treeVertex(uint i [[vertex_id]],uint k [[instance_id]],device const Vertex *verts [[buffer(0)]],
                               device const Tree *trees [[buffer(1)]],constant Frame &f [[buffer(2)]]){
    Vertex a=verts[i];Tree t=trees[k];
    Grown w=treePose(a,t,a.p.xyz,f.eye.w),was=treePose(a,t,a.p.xyz,f.eye.w-1./60.);
    float3 d=w.p-f.eye.xyz;
    float z=dot(d,f.forward.xyz);
    float2 screen=float2(dot(d,f.right.xyz),dot(d,f.up.xyz)/f.up.w)/f.right.w;
    screen+=z*float2(2,-2)*f.viewport.zw/f.viewport.xy;
    Interpolants o;
    o.pos=float4(screen,nearPlane(f),z);
    o.world=w.p;o.before=was.p;o.normal=float4(w.n,a.n.w);
    // Every tree differs a little in tone, and the shadows between its leaves are cooler.
    float tone=t.look.y*(.86+.28*a.c.w);
    // Gums, peppermints, paperbarks, sheoaks and banksias are olive and greyer than planted exotics;
    // both shares were measured on the reference photographs.
    int species=int(t.look.w)/2;
    bool native=species==1||species==2||(species>5&&species<10)||species==11;
    const bool bloom=fract(t.look.w)>.25;
    float3 season=bloom?a.uv.w>1.5?float3(1.75,.92,7.):float3(.98,1.18,.80):a.p.w<55.5?(native?float3(1.03,.81,.89):float3(.85,.68,.94)):float3(1.);
    o.albedo=float4(tone*season*float3(1.+.05*sin(t.at.x*3.1),1.,1.+.06*sin(t.at.z*2.3)),a.uv.z);
    float layer=a.n.w;
    if(a.p.w<55.5&&bloom&&a.uv.w<1.5)layer+=9.; // a jacaranda in flower: the last spray and clump
    o.uv=a.uv.xy;o.kind=a.p.w;o.code=layer;
    o.wall=float4(t.look.z,a.uv.w>1.5?1.:0.,t.look.x,t.at.w);
    return o;
}
Skin leaves(float3 p,float3 N,float2 uv,int layer,float4 paint,float4 info,float2 at,constant Frame &f,texture2d_array<float> foliage){
    constexpr sampler card(coord::normalized,address::clamp_to_edge,filter::linear,mip_filter::linear,max_anisotropy(2));
    float4 t=foliage.sample(card,uv,uint(layer));
    float2 px=dfdx(uv*512.),py=dfdy(uv*512.);
    // Small mips lose thin leaves, so raise their cover as they shrink.
    float cover=t.a*(1.+.22*max(0.f,.5f*log2(max(dot(px,px),dot(py,py)))));
    float grain=fract(52.9829189*fract(dot(at+float(int(f.eye.w*60.)%16)*5.588238,float2(.06711056,.00583715))));
    float keep=1.;
    float3 view=unit(p-f.eye.xyz);
    if(info.y>.5){
        // A picture card that is seen nearly edge on gives way to the ones that face the viewer.
        keep=smoothstep(.22,.62,abs(dot(unit(N),view)));
        float3 side=unit(cross(float3(0.,1.,0.),view)+float3(1.e-4,0.,0.));
        float2 q=fract(uv*2.)*2.-1.;
        N=abs(N.y)>.5?float3(q.x*.7,.8,q.y*.7):side*q.x*sign(dot(cross(float3(0.,1.,0.),N),side)+1.e-4)*.75-view*.55+float3(0.,.45-q.y*.5,0.);
    }
    if(info.x>=0.){if(grain>info.x*keep)pierce();}
    else if(grain<=1.+info.x||grain>keep)pierce();
    if(cover<.5)pierce();
    float3 c=t.rgb*paint.rgb*mix(.45,.78,paint.w);
    if(info.y>.5)c*=.74; // the picture already holds its own shadows
    // Each card stands for many leaves at many angles, so its shine is spread wide.
    Skin s=plainSkin(max(c,0.),unit(N),info.y>.5?.92:.84);
    s.ao=info.y>.5?.8:paint.w;s.f0=.012;
    return s;
}
// Bark by kind: mottled plane, smooth gum, furrowed, paper, smooth grey, burnt.
Skin barkSkin(float3 P,float3 N,float2 uv,int type,constant Frame &f,texture2d<float> noises){
    float4 a=noises.sample(tiled,uv*float2(.9,.33)),b=noises.sample(tiled,uv*float2(3.7,1.1)),furrow=noises.sample(tiled,uv*float2(4.6,.42));
    float3 c;float rough=.86,relief=.5;float2 g=b.ba*2.-1.;
    if(type==0){
        c=mix(float3(.30,.27,.19),float3(.50,.47,.35),smoothstep(.42,.50,a.r));
        c=mix(c,float3(.17,.155,.11),smoothstep(.58,.64,a.g)*.8);relief=.35;
    }else if(type==1){
        c=mix(float3(.62,.56,.47),float3(.71,.67,.60),a.r);
        c=mix(c,float3(.46,.36,.30),smoothstep(.60,.80,a.g)*.55);
        c*=.90+.14*b.r;relief=.12;rough=.62;
    }else if(type==2){
        float crack=smoothstep(.30,.62,furrow.g);
        c=mix(float3(.055,.043,.034),float3(.20,.158,.122),crack)*(.8+.4*a.r);relief=1.1;g=furrow.ba*2.-1.;
    }else if(type==3){
        float peel=noises.sample(tiled,uv*float2(.7,3.1)).g;
        c=mix(float3(.33,.26,.19),float3(.60,.52,.42),smoothstep(.34,.60,peel))*(.85+.3*b.r);relief=.7;
    }else if(type==4)c=mix(float3(.145,.125,.105),float3(.30,.275,.235),a.r*.7+b.r*.3),relief=.4;
    else c=float3(.020,.018,.017)*(.6+.9*b.g),relief=1.;
    float3 T=unit(cross(float3(0.,1.,.001),N)),B=cross(N,T);
    Skin s=plainSkin(c,unit(N+(T*g.x+B*g.y)*relief*saturate(1.4-distance(P,f.eye.xyz)*.03)),rough);
    s.ao=.75;
    return s;
}
// Tyre smoke, steam and dust: soft balls that thin out towards their edges.
float3 smokeOver(float3 c,float3 d,float dist,constant Frame &f){
    for(int i=0;i<8;i++){
        float4 q=f.puffs[i];
        if(q.w<=0.)continue;
        float r=floor(q.w)/64.,dense=fract(q.w);
        float3 o=q.xyz-f.eye.xyz;
        float along=dot(o,d),miss=dot(o,o)-along*along;
        if(miss>r*r)continue;
        float reach=sqrt(r*r-miss),from=max(along-reach,0.f),to=min(along+reach,dist);
        if(to<=from)continue;
        float3 at=f.eye.xyz+d*(from+to)*.5;
        float curl=noise(at.xz*2.1+at.y*float2(1.7,-1.1)+float(i)*7.3)*.65+noise(at.xz*6.3-at.y*float2(2.9,3.7))*.35;
        // Ragged, feathered edges, or a dense puff would show its sphere.
        float edge=saturate(1.-miss/(r*r)*(.70+.62*curl));
        float a=.82*(1.-exp(-dense*3.6*(to-from)/(2.*r)*edge*edge*edge*(.25+1.5*curl)));
        float3 light=irradiance(float3(0.,1.,0.),f)*.8+sunWhite(f)*f.sun.w*.30+float3(.020,.016,.012)*f.beam.w;
        if(f.boreLight.w>5.)light=float3(.14,.13,.11)*f.boreLight.x;
        c=mix(c,light*.60,a);
    }
    return c;
}
// People ------------------------------------------------------------------------------------------
// Figures bend with four joints per vertex. rows holds three lines of a matrix for each joint.
// Someone: feet and heading; figure plus 64 times the place of their clothes at full size plus 1024 for uniforms, first
// row, lean, random number and height; last frame's feet.
struct Someone {float4 place,look,was;};
struct Bent {float3 p,n,before,right;};
Bent bodyPose(Vertex a,Someone who,device const float4 *rows){
    int first=int(who.look.y+.5);
    int pair0=int(a.uv.z+.5),pair1=int(a.uv.w+.5);
    int joints[4]={pair0%32,pair0/32,pair1%32,pair1/32};
    float weights[4]={a.c.x,a.c.y,a.c.z,a.c.w};
    float4 p=float4(a.p.xyz,1.);
    float3 q=float3(0.),n=float3(0.),t=float3(0.);
    // The direction in which the pictures run to the right.
    float3 side=unit(cross(a.n.xyz,abs(a.n.y)<.9?float3(0.,1.,0.):float3(1.,0.,0.)));
    float turn=(abs(a.p.w)-1.)*2.*pi;
    float3 right=side*cos(turn)+cross(a.n.xyz,side)*sin(turn);
    for(int i=0;i<4;i++){
        if(weights[i]<=0.)continue;
        int k=first+joints[i]*3;
        float4 r0=rows[k],r1=rows[k+1],r2=rows[k+2];
        q+=weights[i]*float3(dot(r0,p),dot(r1,p),dot(r2,p));
        n+=weights[i]*float3(dot(r0.xyz,a.n.xyz),dot(r1.xyz,a.n.xyz),dot(r2.xyz,a.n.xyz));
        t+=weights[i]*float3(dot(r0.xyz,right),dot(r1.xyz,right),dot(r2.xyz,right));
    }
    q*=fract(who.look.w)*2.;
    // Somebody who has fallen lies on their back.
    float fallen=max(who.look.z,0.f),tilt=fallen*1.5,s=sin(tilt),c=cos(tilt);
    q=float3(q.x,q.y*c-q.z*s+.14*fallen,q.y*s+q.z*c);n=float3(n.x,n.y*c-n.z*s,n.y*s+n.z*c);t=float3(t.x,t.y*c-t.z*s,t.y*s+t.z*c);
    s=sin(who.was.w);c=cos(who.was.w);
    Bent r;
    r.before=who.was.xyz+float3(q.x*c-q.z*s,q.y,q.x*s+q.z*c);
    s=sin(who.place.w);c=cos(who.place.w);
    r.p=who.place.xyz+float3(q.x*c-q.z*s,q.y,q.x*s+q.z*c);
    r.n=unit(float3(n.x*c-n.z*s,n.y,n.x*s+n.z*c));
    r.right=float3(t.x*c-t.z*s,t.y,t.x*s+t.z*c);
    return r;
}
vertex float4 personLight(uint i [[vertex_id]],uint k [[instance_id]],device const Vertex *v [[buffer(0)]],
                          device const Someone *people [[buffer(1)]],constant Frame &f [[buffer(2)]],device const float4 *rows [[buffer(3)]]){
    if(int(v[i].n.w)==2)return float4(0.); // loose hair casts no shade of its own
    return float4(sunCoord(bodyPose(v[i],people[k],rows).p,f),1);
}
vertex float4 personNear(uint i [[vertex_id]],uint k [[instance_id]],device const Vertex *v [[buffer(0)]],
                         device const Someone *people [[buffer(1)]],constant Frame &f [[buffer(2)]],device const float4 *rows [[buffer(3)]]){
    if(int(v[i].n.w)==2)return float4(0.);
    return float4(nearSun(bodyPose(v[i],people[k],rows).p,f),1);
}
struct Strand {float4 pos [[position]];float2 uv;float layer [[flat]];float part [[flat]];};
vertex Strand personPort(uint i [[vertex_id]],uint k [[instance_id]],device const Vertex *v [[buffer(0)]],
                         device const Someone *people [[buffer(1)]],constant Frame &f [[buffer(2)]],device const float4 *rows [[buffer(3)]]){
    Strand o;
    o.pos=float4(portSun(bodyPose(v[i],people[k],rows).p,f),1.);
    o.uv=v[i].uv.xy;o.layer=fmod(people[k].look.x,64.);o.part=floor(v[i].n.w);
    return o;
}
fragment void personCut(Strand in [[stage_in]],texture2d_array<float> locks [[texture(17)]]){
    constexpr sampler card(coord::normalized,address::clamp_to_edge,filter::linear,mip_filter::linear);
    int part=int(in.part+.5);
    if((part==2||part==5)&&locks.sample(card,in.uv,uint(in.layer+.5)).a<.45)discard_fragment();
}
struct Body {
    float4 pos [[position]];
    float3 away;            // from the eye, which is finer than places in the city
    float3 before;          // the same point one frame ago
    float3 normal;
    float4 right;           // the direction in which the pictures run to the right, and the height on the body
    float3 uv;              // and the share of the sky that the rest of the body leaves free
    float4 who [[flat]];    // figure, random number, place among the clothes at full size or -1, part of the figure
    float eyes [[flat]];    // one plus a random number for the eyes; negative where the pictures are mirrored
};
// split: every triangle of the people close by is cut into split x split smaller ones, which bulge the way the
// normals at its corners say, so that shoulders and noses have round outlines.
vertex Body personVertex(uint i [[vertex_id]],uint k [[instance_id]],device const Vertex *verts [[buffer(0)]],
                                 device const Someone *people [[buffer(1)]],constant Frame &f [[buffer(2)]],device const float4 *rows [[buffer(3)]],
                                 constant int &split [[buffer(4)]]){
    Vertex a=verts[split<2?i:0u];
    Bent w;
    float part,sky;
    if(split<2){
        w=bodyPose(a,people[k],rows);
        part=floor(a.n.w);sky=fract(a.n.w);
    }else{
        int cut=split,many=3*cut*cut,whole_=int(i)/many,rest=int(i)-whole_*many,small=rest/3,corner=rest%3;
        // Row and place of the small triangle, and of its corner. Every second one stands on its tip.
        int row=0;
        while((row+1)*(row+1)<=small)row++;
        int place=small-row*row,down=place%2,c=place/2,r=row;
        if(down==0){if(corner>0)r++;if(corner==2)c++;}
        else if(corner==1){r++;c++;}
        else if(corner==2)c++;
        float3 b=float3(float(cut-r),float(r-c),float(c))/float(cut);
        Vertex v0=verts[whole_*3],v1=verts[whole_*3+1],v2=verts[whole_*3+2];
        Bent p0=bodyPose(v0,people[k],rows),p1=bodyPose(v1,people[k],rows),p2=bodyPose(v2,people[k],rows);
        a.p=v0.p*b.x+v1.p*b.y+v2.p*b.z;a.uv=v0.uv*b.x+v1.uv*b.y+v2.uv*b.z;
        part=floor(v0.n.w);sky=dot(b,fract(float3(v0.n.w,v1.n.w,v2.n.w)));
        w.p=p0.p*b.x+p1.p*b.y+p2.p*b.z;w.before=p0.before*b.x+p1.before*b.y+p2.before*b.z;
        w.n=p0.n*b.x+p1.n*b.y+p2.n*b.z;w.right=p0.right*b.x+p1.right*b.y+p2.right*b.z;
        if(part!=2.&&part!=3.&&part!=5.){ // loose hair is flat, and eyes are round enough
            float3 bulge=.6*(b.x*dot(p0.p-w.p,p0.n)*p0.n+b.y*dot(p1.p-w.p,p1.n)*p1.n+b.z*dot(p2.p-w.p,p2.n)*p2.n);
            bulge*=smoothstep(.15,.45,sky); // not where cloth lies upon cloth
            w.p+=bulge;w.before+=bulge;
        }
        w.n=unit(w.n);
    }
    float3 d=w.p-f.eye.xyz;
    float z=dot(d,f.forward.xyz);
    float2 screen=float2(dot(d,f.right.xyz),dot(d,f.up.xyz)/f.up.w)/f.right.w;
    screen+=z*float2(2,-2)*f.viewport.zw/f.viewport.xy;
    float code=people[k].look.x,plain=step(1024.,code),slot=floor((code-1024.*plain)/64.),random=floor(people[k].look.w)/999.;
    Body o;
    o.pos=float4(screen,nearPlane(f),z);
    if(people[k].look.z<-.5)sky*=.62; // in a bus less of the sky is to be seen
    o.away=d;o.before=w.before;o.normal=w.n;o.right=float4(w.right,a.p.y);o.uv=float3(a.uv.xy,sky/.98);
    o.who=float4(code-1024.*plain-64.*slot,plain>.5?.5:random,slot-1.,part);o.eyes=(1.+random)*(a.p.w<0.?-1.:1.);
    return o;
}
// Clothes differ in hue, strength and tone from person to person. Jeans stay blue.
float3 dyed(float3 c,float seed){
    float3 s=pow(max(c,1.e-5),float3(1./2.2));
    float light=dot(s,float3(.3,.59,.11));
    float denim=smoothstep(1.04,1.22,s.b/max(s.r,.02f));
    float a=(seed-.5)*mix(1.3,.25,denim),ca=cos(a),sa=sin(a);
    float3 k=float3(.57735),v=s-light;
    v=v*ca+cross(k,v)*sa+k*dot(k,v)*(1.-ca);
    v*=mix(mix(.35,1.,fract(seed*3.77)),mix(.65,1.,fract(seed*5.31)),denim);
    return pow(max(light+v,0.)*mix(.74,1.12,fract(seed*7.31)),float3(2.2));
}
// Where somebody looks for a second or two, as a turn of the eye.
float2 glance(float beat,float seed){return float2(hash21(float2(beat,seed*911.)),hash21(float2(beat+57.,seed*911.)))-.5;}
// Skin, hair, eyes and cloth from the figure's pictures (streets/people_maps.py). The page has clothes on the left and
// the head on the right. Its alpha is brighter than the middle on bare skin, and grows with the gloss on both sides of it.
fragment Surface figure(Body in [[stage_in]],texture2d<float> noises [[texture(10)]],texture2d_array<float> pages [[texture(16)]],
                        texture2d_array<float> locks [[texture(17)]],texture2d_array<float> relief [[texture(20)]],
                        texture2d_array<float> strands [[texture(21)]],texture2d_array<float> closer [[texture(22)]],constant Frame &f [[buffer(2)]]){
    constexpr sampler page(coord::normalized,address::clamp_to_edge,filter::linear,mip_filter::linear,max_anisotropy(8));
    float3 N=unit(in.normal),smooth_=N,e=unit(in.away);
    uint who=uint(in.who.x+.5);
    int part=int(in.who.w+.5);
    float open=saturate(in.uv.z),seed=in.who.y,far=length(in.away);
    float2 at=in.uv.xy;
    // The pictures run to the right along one of these and down along the other.
    float3 right=unit(in.right.xyz-N*dot(in.right.xyz,N)),down=cross(N,right)*sign(in.eyes);
    float2 whole_=float2(at.x*2.,at.y),across=dfdx(whole_)*2048.,along=dfdy(whole_)*2048.;
    const bool behind=fromBehind(in.away,smooth_,e);
    Skin s;int kind=60;
    float streak=0.;
    if(part==6){
        s=plainSkin(locks.sample(page,at,who).rgb,N,.30); // a helmet
        s.f0=.045;
    }else if(part==2||part==5){
        float4 c=locks.sample(page,at,who);
        // Fine ends of the hair show in some frames only. The settled picture has them half clear.
        float grain=fract(52.9829189*fract(dot(floor(in.pos.xy),float2(.06711056,.00583715)))+f.viewport.z*5.3+f.viewport.w*3.7);
        if(c.a<mix(.22,.72,grain))discard_fragment();
        if(part==2)c.rgb=mix(float3(dot(c.rgb,float3(.3,.6,.1))),c.rgb,.82);
        s=plainSkin(c.rgb*mix(.72,1.12,fract(seed*5.1)),N,.42);
        streak=c.g/max(locks.sample(page,at,who,level(4.)).g,.004f)-1.;
        if(part==2)kind=Hair;
        else s.rough=.85;
    }else{
        bool shut=false;
        if(part==3&&far<12.){
            // Eyes jump from one thing to the next, and the lids close over them every few seconds.
            float own=abs(in.eyes)-1.,time=f.eye.w+own*97.,stay=mix(1.,2.4,fract(own*13.7)),beat=time/stay,b=floor(beat);
            at+=mix(glance(b-1.,own),glance(b,own),saturate((beat-b)*stay/.05))*float2(.012,.007);
            float pause=mix(2.6,5.8,fract(own*5.7)),since=fract(time/pause)*pause;
            float lid=smoothstep(0.,.07,since)*(1.-smoothstep(.10,.24,since));
            shut=in.uv.y<.931+mix(-.036,.026,lid);
            if(shut)at=float2(.7025,.268);
        }
        float4 c=pages.sample(page,at,who);
        if(part==0&&in.who.z>-.5){
            // The clothes of whoever stands close by, at full size.
            float fine=1.-smoothstep(.7,1.6,max(length(across),length(along)));
            if(fine>0.)c.rgb=mix(c.rgb,closer.sample(page,whole_,uint(in.who.z+.5),level(0.)).rgb,fine);
        }
        // The library was photographed under warm lamps. Skin and hair are a little paler in daylight.
        if(c.a>.5||part==1)c.rgb=mix(float3(dot(c.rgb,float3(.3,.6,.1))),c.rgb,.82);
        float2 lean=relief.sample(page,at,who).rg*(255./127.)-128./127.;
        if(shut)part=1;
        else if(part!=3)N=unit(N*sqrt(max(1.-dot(lean,lean),.05f))+right*lean.x+down*lean.y);
        if(part==3){
            // Wet, with the sky and the street in it.
            s=plainSkin(c.rgb*.62,N,mix(.10,.45,smoothstep(5.,12.,far)));
            s.f0=.025;kind=Eye;
        }else if(c.a>.5||shut){
            float gloss=saturate((c.a-.57)/.43);
            s=plainSkin(c.rgb*mix(.71,.85,fract(seed*11.3))*(1.-.20*smoothstep(.36,.62,c.g)),N,mix(.66,.44,gloss)); // the palest are a little too pale
            s.f0=mix(.018,.030,gloss);kind=Flesh;
        }else{
            float gloss=saturate(c.a/.43);
            if(part==1){
                // Towards the hairline the skin shows through.
                s=plainSkin(c.rgb*mix(.72,1.12,fract(seed*5.1)),N,mix(.72,.42,gloss));
                streak=c.g/max(pages.sample(page,at,who,level(5.)).g,.004f)-1.;
                kind=Hair;
            }
            else{
                s=plainSkin(dyed(c.rgb,seed),N,mix(.88,.34,gloss));
                s.f0=mix(.030,.055,gloss);
            }
        }
    }
    if(kind==Hair){
        // The lighting pass needs to know which way the strands run. They never lie quite flat.
        float2 w=strands.sample(page,float2(part==2?.5+at.x*.5:at.x-.5,at.y),who).rg*2.-1.;
        float a=.5*atan2(w.y,w.x+1.e-4);
        float2 run=float2(cos(a),sin(a));
        if(far<6.){
            float fine=strandGrain(noises,at*float2(part==2?1024.:2048.,1024.),run,max(length(across),length(along))*(part==2?.5:1.))*(1.-smoothstep(4.,6.,far));
            s.albedo*=1.+.16*fine;
            streak+=.42*fine;
        }
        s.emit=unit(right*run.x+down*run.y+N*clamp(streak*.30,-.28,.28))*clamp(1.+streak*.9,.25,1.9)*(part==2?.7:1.);
        s.f0=.046;
    }else{
        // Keep the side that is looked at, and bend relief that would face away back towards the eye.
        if(behind)s.normal=-s.normal;
        float away=dot(s.normal,e)+.04;
        if(away>0.)s.normal=unit(s.normal-e*away);
    }
    s.ao=open*mix(.55,1.,smoothstep(0.,.35,in.right.w));
    Surface o=packSkin(s,kind);
    o.motion=half2(travelled(in.pos.xy,in.before,f));
    return o;
}
Skin bulb(float3 N,float lit,float3 tint,float within,constant Frame &f){
    float night=max(within,f.live.x<.5?f.forward.w:f.beam.w);
    Skin s=plainSkin(tint*tint*.10+.02,N,.10);
    s.f0=.06;s.emit=tint*tint*lit*mix(4.5,1.6,night);
    return s;
}
// What the glass of a vehicle shows: a shallow cabin with seats, whoever sits in them, and daylight
// through the far windows. Positions and rays are in the vehicle's frame (+x right, -z forward).
struct Cab {float half_,floor_,belt,roof,front,back,seat;};
Cab cabOf(int model){
    Cab c;
    if(model==0){c.half_=.72;c.floor_=.45;c.belt=.88;c.roof=1.36;c.front=-.92;c.back=1.25;c.seat=.30;}
    else if(model==1){c.half_=.75;c.floor_=.55;c.belt=.98;c.roof=1.56;c.front=-.92;c.back=1.50;c.seat=.30;}
    else if(model==2){c.half_=.74;c.floor_=.45;c.belt=.88;c.roof=1.43;c.front=-.92;c.back=1.62;c.seat=.30;}
    else if(model==3){c.half_=.76;c.floor_=.65;c.belt=1.10;c.roof=1.74;c.front=-.98;c.back=1.02;c.seat=.30;}
    else if(model==4){c.half_=.84;c.floor_=.70;c.belt=1.17;c.roof=1.88;c.front=-1.75;c.back=-.25;c.seat=-.72;}
    else{c.half_=1.0;c.floor_=1.0;c.belt=1.45;c.roof=2.38;c.front=-3.9;c.back=-2.42;c.seat=-2.82;}
    return c;
}
// How far along a ray an ellipsoid lies, or -1.
float ellipsoid(float3 p,float3 r,float3 c,float3 s){
    float3 o=(p-c)/s,d=r/s;
    float a=dot(d,d),b=dot(o,d),q=b*b-a*(dot(o,o)-1.);
    return q<0.?-1.:(-b-sqrt(q))/a;
}
// Someone in a seat, facing forward, made of a few round shapes: their colour, and one where the ray meets them.
float4 sitter(float3 p,float3 r,float3 head,float3 shirt,float3 skin,float3 hair,float3 light){
    float best=1.e4;float3 c=float3(0.),n=float3(0.,1.,0.);
    for(int i=0;i<7;i++){
        // Chest, two arms, neck, head, hair, shoulders.
        float side=i==1?-1.:1.;
        float3 at=head+(i==0?float3(0.,-.40,.035):i<3?float3(side*.218,-.385,-.012):i==3?float3(0.,-.135,.018):i==4?float3(0.):i==5?float3(0.,.020,.016):float3(0.,-.232,.028));
        float3 size=i==0?float3(.178,.235,.112):i<3?float3(.054,.175,.068):i==3?float3(.050,.085,.054):i==4?float3(.074,.112,.094):i==5?float3(.081,.106,.098):float3(.232,.078,.088);
        float t=ellipsoid(p,r,at,size);
        if(t<=0.||t>=best+(i==5?.012:0.))continue;
        float3 q=p+r*t-head;
        if(i==5&&q.y<.030+.55*(-.020-q.z)&&q.z<.012+.5*q.y)continue; // the hair leaves the face free
        best=min(best,t);n=unit((p+r*t-at)/(size*size));
        c=i<3||i==6?shirt:i<5?skin:hair;
        if(i==4&&n.z<-.2){
            float2 eye=float2(abs(q.x)-.030,(q.y-.012)*1.5);
            c*=1.-.38*(1.-smoothstep(.006,.016,length(eye)));
            c*=1.-.30*(1.-smoothstep(.004,.010,abs(q.y+.052)))*(1.-smoothstep(.018,.028,abs(q.x)));
        }
    }
    return float4(c*light*(.50+.30*n.y+.28*abs(n.x)+.12*max(-n.z,0.f)),best<9.e3?1.:0.);
}
// What lies beyond a car, before a ray has looked.
float3 beyond(float3 r,Tube t,constant Frame &f){
    float3 up=irradiance(float3(0.,1.,0.),f),beam=sunWhite(f)*max(f.sun.y,0.f)*f.sun.w;
    if(t.within>0.)return tubeLight(t,float3(0.,1.,0.),f)*.32+up*tubeSky(t,float3(0.,1.,0.));
    return mix((up+beam)*.17,up*1.35,smoothstep(-.02,.30,r.y))+float3(1.,.72,.42)*(f.live.x<.5?f.forward.w:f.beam.w)*.03;
}
// The inside of a car, and in the fourth number how much of a ray leaves it again by the far windows.
float4 carCabin(float3 p,float3 r,int model,float seed,bool driven,bool mine,float3 inside){
    Cab b=cabOf(model);
    float3 lo=float3(-b.half_,b.floor_,b.front),hi=float3(b.half_,b.roof,b.back);
    float3 to=(select(lo,hi,r>0.)-p)/select(max(r,1.e-4f),min(r,-1.e-4f),r<0.);
    float t=max(0.f,min(to.x,min(to.y,to.z)));
    float3 q=p+r*t;
    // The far windows, between the belt line and the roof, less the pillars.
    float open=smoothstep(b.belt-.02,b.belt+.03,q.y)*(1.-smoothstep(b.roof-.10,b.roof-.05,q.y));
    if(t==to.x)open*=smoothstep(.030,.055,abs(q.z-(b.seat-.03)))*(1.-smoothstep(b.back-.34,b.back-.22,q.z));
    else if(t!=to.z)open=0.;
    float3 c=inside*float3(.045,.046,.050)*(1.-open);
    float3 cloth=inside*mix(float3(.040,.042,.046),float3(.16,.14,.11),step(.7,fract(seed*7.3)));
    for(int i=0;i<4;i++){
        float side=i%2==0?.37:-.37,row=i<2?b.seat:b.seat+.86;
        if(i>=2&&b.back<b.seat+.9)break;
        // The bench at the back reaches from door to door.
        float seat=max(i<2?seatOcclusion(p,r,float3(side,b.belt-.05,row),float3(.24,.30,.10)):seatOcclusion(p,r,float3(0.,b.belt-.08,row),float3(.62,.27,.10)),seatOcclusion(p,r,float3(side,b.belt+.245,row+.03),float3(.135,.062,.045)));
        seat*=step(0.,dot(float3(side,b.belt,row)-p,r));
        c=mix(c,cloth,seat);open*=1.-seat;
        float who=fract(seed*13.7+float(i)*.379);
        if(driven&&(i==0||who<(i==1?.34:.12))){
            float3 h=hash32(float2(seed*311.,float(i)*3.1)),shirt=mix(float3(dot(h,float3(.333))),h,.35)*.40+.03,skin=mix(float3(.36,.21,.14),float3(.10,.055,.035),fract(who*5.3));
            float3 hair=mix(float3(.026,.018,.013),float3(.095,.058,.032),step(.55,fract(who*9.7)))*(fract(who*17.3)>.88?2.6:1.);
            if(mine){shirt=float3(.055,.105,.145);skin=float3(.40,.25,.18);hair=float3(.42,.30,.14);} // the player's own looks
            float4 someone=sitter(p,r,float3(side,b.belt+.29,row-.13),shirt*.55,skin*.9,hair,inside);
            c=mix(c,someone.rgb,someone.a);open*=1.-someone.a;
        }
    }
    return float4(c,open);
}
// doors: the glass of a door, which shows the way in and nobody in their seats.
float3 busCabin(float3 p,float3 r,float nose,float seed,bool lit,bool doors,float3 inside,float3 outside,float3 lamp){
    float3 lo=float3(-1.20,.42,nose+.30),hi=float3(1.20,2.45,nose+20.);
    float3 to=(select(lo,hi,r>0.)-p)/select(max(r,1.e-4f),min(r,-1.e-4f),r<0.);
    float t=max(0.f,min(to.x,min(to.y,to.z)));
    float3 q=p+r*t,light=inside+(lit?lamp:float3(0.)),c;
    float post=smoothstep(.02,.045,abs(fract((q.z-nose-1.62)/1.47+.5)-.5)*1.47);
    if(t==to.y)c=r.y>0.?light*.55+(lit?lamp*3.*(1.-smoothstep(.05,.09,abs(abs(q.x)-.62))):float3(0.)):light*.10;
    else if(t==to.x)c=q.y>1.27?outside*.24*post+light*.04:light*.30;
    else c=light*.16;
    // Rows of seats on both sides of the aisle, some of them taken.
    for(int i=0;i<2;i++){
        float x=(r.x>0.?-1.:1.)*(i==0?.80:-.80);
        x=i==0?(p.x>0.?-.80:.80):(p.x>0.?.80:-.80);
        float s=(x-p.x)/(abs(r.x)<1.e-3?1.e-3:r.x);
        if(s<0.||s>t)continue;
        float3 a=p+r*s;
        float row=(a.z-nose-1.9)/.80,id=floor(row),dz=(row-id-.5)*.80;
        if(id<0.||id>13.)continue;
        float3 h=hash32(float2(id*3.1+x*7.,seed*531.));
        float back=step(abs(dz-.22),.05)*step(a.y,1.30);
        float bench=step(abs(dz),.24)*step(a.y,.88);
        c=mix(c,light*float3(.03,.13,.09),max(back,bench));
        if(doors)continue;
        // Whoever sits where the ray comes past, and in the rows before and after.
        for(int k=-1;k<2;k++){
            float at=id+float(k);
            if(at<0.||at>13.)continue;
            float3 w=hash32(float2(at*3.1+x*7.,seed*531.));
            if(w.x>.42)continue;
            float3 head=float3(x+(w.y-.5)*.10,1.60+.07*w.z,nose+1.9+(at+.5)*.80+.02),to=head-float3(0.,.22,0.)-p;
            float along=dot(to,r);
            if(along<0.||dot(to,to)-along*along>.26)continue;
            float3 cloth=float3(dot(w,float3(.333)));cloth=mix(cloth,w.zyx,.35)*.34+.035;
            float3 skin=mix(float3(.34,.20,.13),float3(.10,.055,.035),fract(w.z*3.7)),hair=mix(float3(.026,.018,.013),float3(.12,.075,.040),step(.6,fract(w.y*9.1)));
            float4 someone=sitter(p,r,head,cloth,skin,hair,light);
            c=mix(c,someone.rgb,someone.a);
        }
    }
    // Yellow stanchions down the aisle.
    float s=(-p.x)/(abs(r.x)<1.e-3?1.e-3:r.x);
    if(s>0.&&s<t){float3 a=p+r*s;float d=abs(fract((a.z-nose-1.95)/1.6+.5)-.5)*1.6;c=mix(c,light*float3(.75,.42,.03),1.-smoothstep(.016,.026,d));}
    // The driver sits high on the right, behind the windscreen.
    float4 driver=sitter(p,r,float3(.72,1.92,nose+1.12),float3(.09,.12,.19),float3(.30,.18,.125),float3(.05,.035,.026),light);
    c=mix(c,driver.rgb,driver.a);
    return c;
}
Skin cabinGlass(float3 N,float3 at,float3 ray,float4 info,Tube t,constant Frame &f){
    int model=int(info.x+.5),flags=int(info.z+.5);
    float3 r=unit(ray),up=irradiance(float3(0.,1.,0.),f),beam=sunWhite(f)*max(f.sun.y,0.f)*f.sun.w;
    float night=f.live.x<.5?f.forward.w:f.beam.w;
    float3 outside=beyond(r,t,f),inside=up*.27+beam*.13+float3(.010,.009,.008)*night;
    if(t.within>0.)inside=tubeLight(t,float3(0.,1.,0.),f)*.22+up*tubeSky(t,float3(0.,1.,0.))*.3;
    Skin s=plainSkin(float3(0.),N,.03);
    s.f0=.05;
    float3 c;float tint=.80;
    if(model>=6){
        c=busCabin(at,r,info.w,info.y,(flags&64)!=0,model==7,inside*mix(.24,1.,night),outside*mix(.62,1.,night),float3(1.,.95,.86)*mix(.30,.62,night));
        tint=model==6?.55:.75;
    }else{
        float4 cab=carCabin(at,r,model,info.y,(flags&32)!=0,(flags&256)!=0,inside);
        tint=mix(.74,.34,smoothstep(.26,.40,at.z));
        s.albedo.r=cab.a*tint*.36; // the light behind the car is added with a ray, see lit() in perth.metal
        c=cab.rgb;
    }
    s.emit=c*tint;
    return s;
}
