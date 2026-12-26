#pragma once

// The ordinary water program stays unchanged when the event packet is empty.
// The active variant uses the existing water normal, reflection and foam paths.
namespace WaterInteractions {
inline const char *ShadingSource() {
    return R"HLSL(
struct SurfaceReaction {
    float2 slope;
    float foam;
    float hullFoam;
    float trough;
    float boil;
    float clock;
    float4 stain;
    float4 film;
};
// b = heading vector, remaining strength and age in game seconds.
// c = kind, fraction submerged, half beam and time since the deck went under.
// Keep the moving froth and the much slower surface residue independent.
void wreckReaction(inout SurfaceReaction r,float2 delta,float reach,float4 b,float4 c,
                   float wet,float footprint)
{
    [branch] if(wet<=0.0 || dot(delta,delta)>=reach*reach) return;
    float2 side=float2(-b.y,b.x);
    float2 p=float2(dot(delta,b.xy),dot(delta,side));
    bool submerged=c.x>10.5;
    float age=b.w, after=max(c.w,0.0), sink=c.y;
    float breath=submerged ? smoothstep(0.35,1.3,age) : 1.0;
    float surge=c.w<0.0 ? 0.0 : 1.0-smoothstep(0.0,2.4,after);
    float gain=b.z*wet*breath;
    float halfLength=reach/2.15;
    float beam=max(c.z,halfLength*0.19);
    float2 drift=float2(0.42,-0.23)*min(age,22.0);
    float2 q=p-drift;
    float eddy=oceanNoise(q*0.075+float2(-0.15,0.13)*age);
    float patch=oceanNoise(q*0.036+0.74*eddy+float2(0.045,-0.052)*age);
    float2 axis=float2(0.83*halfLength,0.86*beam);
    // Measure wash across the beam, even near the bow. Scaling a radial
    // ring by the hull length would send thick white lobes out of each end.
    float cap=max(0.0,abs(p.x)-max(axis.x-axis.y,0.0));
    float d=length(float2(cap,p.y))/axis.y;
    float2 radial=delta*rsqrt(max(dot(delta,delta),0.01));
    float2 swirl=float2(-radial.y,radial.x);
    float edge=d-0.95+(patch-0.5)*0.32;
    float turbulence=gain*(1.0-smoothstep(1.0,submerged ? 5.0 : 4.0,after));
    [branch] if(turbulence>0.0) {
        float churn=sin(edge*8.0-age*5.2+eddy*4.4);
        float lace=smoothstep(0.18,0.8,eddy*0.54+patch*0.46+0.14*churn);
        float wake=1.0-smoothstep(0.01,0.44+0.21*sink,abs(edge-after*0.12));
        float vent=1.0-smoothstep(0.12,1.05,d+(patch-0.5)*0.42);
        float first=1.0-smoothstep(0.0,2.3,age);
        float wash=wake*(0.46+0.52*sink+0.43*first)+vent*(0.17+surge+0.25*sink);
        float mass=turbulence*min(wash,1.5);
        r.slope+=mass*(radial*(0.17*churn-0.22*surge)+swirl*(0.48*(patch-0.5)));
        r.hullFoam=max(r.hullFoam,saturate(mass*(0.1+0.53*lace)*(submerged ? 0.43 : 0.68)));
        r.trough=max(r.trough,saturate(mass*(0.23+0.68*surge)));
        float air=turbulence*(vent*(submerged ? 1.6 : 0.8)+wake*(0.48+0.62*sink));
        if(air>r.boil) {r.boil=air; r.clock=age;}
    }
    // Bits of wreckage ride the slick. Generate them in hull-local cells
    // so they drift continuously across camera cuts and saved games.
    [branch] if(submerged || age<0.3) return;
    float spread=smoothstep(0.3,8.0,age);
    float2 zone=q/(axis*float2(1.05+0.4*spread,1.6+0.86*spread));
    float oil=gain*smoothstep(0.3,2.0,age)*
        (1.0-smoothstep(0.34,1.06,length(zone)+(patch-0.5)*0.71));
    [branch] if(oil<=0.0) return;
    float3 sheen=lerp(float3(0.008,0.017,0.022),float3(0.056,0.039,0.058),
                     smoothstep(0.47,0.74,patch+0.14*eddy));
    float opacity=oil*(0.52+0.44*eddy);
    float spacing=clamp(beam*0.54,7.0,11.0)*(1.0+0.34*spread);
    float2 cell=q/spacing;
    float2 key=floor(cell);
    float seed=oceanHash(key);
    float2 jitter=float2(oceanHash(key+7.0),oceanHash(key-12.0));
    float2 local=frac(cell)-0.5+0.41*(jitter-0.5);
    float theta=6.28*jitter.x+0.24*sin(1.3*age+seed*4.0);
    float2 dir=float2(cos(theta),sin(theta));
    float2 uv=float2(dot(local,dir),dot(local,float2(-dir.y,dir.x)));
    float2 extent=float2(0.062+0.145*jitter.y,0.031+0.057*jitter.x);
    float dist=max(abs(uv.x+0.4*uv.y)-extent.x,abs(uv.y)-extent.y+0.18*uv.x);
    float aa=clamp(footprint/spacing,0.012,0.14);
    float chip=(1.0-smoothstep(-aa,aa,dist))*smoothstep(0.60,0.82,seed);
    float rim=smoothstep(0.36,1.0,uv.y/extent.y);
    sheen=lerp(sheen,float3(0.018,0.013,0.009)+0.12*rim,chip);
    opacity=lerp(opacity,saturate(oil*1.55),chip);
    if(opacity>r.film.a) r.film=float4(sheen,opacity);
}
// Two pressure waves can share a packet slot in a barrage. Use the same
// profile as Event::front and Event::width on the displaced mesh.
float2 pressureProfile(float radius,float t) {
    return float2(radius*(0.045+0.9*t*(1.45-0.45*t)),0.032*radius+min(0.055*radius,2.4));
}
float3 fieldTint(float kind) {
    // Green toxin, blue Beta, violet Gamma, yellow-green radiation.
    return kind<5.5 ? float3(0.19,0.67,0.17) : kind<6.5 ? float3(0.10,0.52,0.92)
         : kind<7.5 ? float3(0.65,0.19,0.78) : float3(0.62,0.72,0.12);
}
// Keep the radial limit in sync with Event::bedRadius.
float2 pressureBed(float2 delta,float reach,float gain,float t,float noise) {
    float radius=max(2.0,(reach-19.0)*0.39);
    float d2=dot(delta,delta);
    [branch] if(d2>=radius*radius) return 0;
    float r=sqrt(d2)/radius+noise;
    float fade=gain*(1.0-smoothstep(0.32,1.0,t));
    float front=0.28+0.5*smoothstep(0.0,0.6,t);
    return fade*float2(1.0-smoothstep(0.04,front,r),1.0-smoothstep(0.0,0.24,abs(r-front)));
}
// A transient disturbance belongs on the actual refracted bed. The surface
// loop sees a different point on the view ray. Reuse its bounded packet and
// the bed's own gravel samples, without a second texture or a simulation.
float3 waterBedReaction(float3 scene,float2 p,float level,float depth,float terrain,float grain) {
    float visibility=terrain*smoothstep(0.05,0.9,depth)*(1.0-smoothstep(3.0,36.0,depth));
    float4 bounds=AircraftRippleHeader[0];
    [branch] if(bounds.y<=0.0 || visibility<=0.0 || any(abs(p-bounds.zw)>bounds.y)) return scene;
    float2 sediment=0; // Dark disturbed centre and pale suspended silt.
    float4 stain=0;
    float grainOffset=(grain-0.5)*0.23;
    [loop] for(int i=0;i<(int)bounds.x && i<aircraftRippleMaxEvents;++i) {
        int j=i*aircraftRippleEventRegisters;
        float4 a=AircraftRippleEvents[j], b=AircraftRippleEvents[j+1], c=AircraftRippleEvents[j+2];
        if(abs(level-a.z)>2.0 || c.x<2.5 || c.x>8.5) continue;
        float2 delta=p-a.xy;
        if(c.x==3.0 && c.w>0.0) {
            sediment=max(sediment,pressureBed(delta,a.w,c.z,c.y,grainOffset));
            sediment=max(sediment,pressureBed(p-b.xy,b.z,c.w,b.w,grainOffset));
            continue;
        }
        float t=c.y>0.0 ? saturate(b.w/c.y) : 0.0;
        if(c.x==3.0) {
            sediment=max(sediment,pressureBed(delta,a.w,b.z,t,grainOffset));
        } else {
            float d2=dot(delta,delta);
            if(d2>=a.w*a.w) continue;
            float weight=b.z*(1.0-smoothstep(0.28,1.0,sqrt(d2)/a.w+grainOffset));
            // Heat stirs pale sediment. A live cloud tints the bottom
            // only while its damage field is present.
            if(c.x==4.0) sediment.y=max(sediment.y,weight*(1.0-smoothstep(0.25,1.0,t)));
            else if(weight>stain.a) stain=float4(fieldTint(c.x),weight);
        }
    }
    // Modulate light already reaching the terrain. Overlapping rounds do
    // not accumulate white rings or illuminate the bottom through fog.
    float value=dot(scene,float3(0.2126,0.7152,0.0722));
    float3 bed=scene*(1.0-0.70*saturate(sediment.x));
    bed+=value*float3(0.98,0.80,0.50)*saturate(sediment.y)*(0.4+grain);
    bed=lerp(bed,bed*(0.24+2.05*stain.rgb),saturate(stain.a)*(0.56+0.32*grain));
    return lerp(scene,bed,visibility);
}
void waterReaction(inout SurfaceReaction r,float2 p,float2 delta,float radius,float2 crestShape,
                   float age,float life,float strength,float kind,float wet,float footprint)
{
    float d2=dot(delta,delta);
    if(wet<=0.0 || d2>=radius*radius) return;
    float d=sqrt(d2), q=d/radius;
    float2 radial=delta/max(d,0.01);
    float gain=strength*wet;
    if(kind<3.5) {
        // The slow broad crest also lifts the mesh. The fine trailing
        // ripples and the breaking lip are resolved in the water material.
        float t=saturate(age/max(life,0.01));
        float width=max(crestShape.y,0.01);
        float x=(d-crestShape.x)/width;
        if(x>2.2 || x< -7.0) return;
        float fine=oceanNoise(p*0.26+float2(1.7,-2.1)*t);
        float patch=oceanNoise(p*0.065+float2(-0.72,0.43)*t);
        x+=0.69*(patch-0.5)+0.31*(fine-0.5);
        float fade=gain*(1.0-smoothstep(0.49,1.0,t));
        float crest=exp2(-5.3*x*x);
        // A dark hollow and a second breaking edge keep the wave readable
        // in sun glare as well as over pale sand. Overlap by height, not
        // by adding a white disc for every round in a salvo.
        float tail=x+2.25;
        float hollow=exp2(-2.1*(x+1.15)*(x+1.15));
        float following=exp2(-3.1*tail*tail)*smoothstep(0.06,0.22,t);
        float back=x+4.85;
        float wake=exp2(-1.8*back*back)*smoothstep(0.12,0.36,t);
        float resolved=1.0-smoothstep(0.9,2.8,footprint/width);
        r.slope+=radial*((x+1.15)*hollow*0.31-x*crest*1.18-tail*following*0.43-back*wake*0.21)*fade*resolved;
        r.trough=max(r.trough,saturate(hollow*fade));
        float lace=smoothstep(0.18,0.78,0.58*fine+0.42*patch);
        float lip=crest*(0.24+0.76*lace)+following*(0.04+0.28*lace)+0.12*wake*lace;
        float froth=(1.0-smoothstep(0.0,0.36,t))*(1.0-smoothstep(0.0,0.36,q))*fine;
        r.foam=max(r.foam,saturate((1.17*lip+froth)*fade));
        return;
    }
    float eddy=oceanNoise(p*0.092+float2(0.2,-0.13)*age);
    float patch=oceanNoise(p*0.036+float2(-0.1,0.055)*age+eddy*0.55);
    float mask=gain*(1.0-smoothstep(0.44,1.0,q+(patch-0.5)*0.34));
    if(kind<4.5) {
        if(life>0.0) mask*=1.0-smoothstep(0.32,1.0,age/life);
        float wave=sin(d*0.87-age*14.0+eddy*2.7);
        r.slope+=radial*(0.21*wave*mask);
        r.foam=max(r.foam,saturate(mask*smoothstep(0.34,0.83,eddy+0.14*wave)*0.89));
    } else {
        // Tints end with the actual field. No permanent water texture.
        float3 tint=fieldTint(kind);
        float opacity=mask*(0.36+0.52*patch)*(kind>7.5 ? 0.63 : 1.0);
        if(opacity>r.stain.a) r.stain=float4(tint,opacity);
        mask*=kind>7.5 ? 0.30 : 0.55;
    }
    if(mask>r.boil) {r.boil=mask; r.clock=age;}
}
)HLSL";
}
}
