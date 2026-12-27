#pragma once

// A visual pose on the raised dam grid. No Object, PhysicsUpdate, random
// stream, or simulation transform participates in this integration.
#include "Platform/WaterFlood.h"

namespace WaterFlood {
enum class Cargo : unsigned char { Tree, Infantry, Vehicle };

struct Drift {
    Cargo kind=Cargo::Tree;
    Vec at{},velocity{};
    float z=0,heading=0,extent=0,spin=0,age=0;
    bool tree() const { return kind==Cargo::Tree; }
    float weight() const { return kind==Cargo::Vehicle ? sat((extent-6.f)/12.f) : 0.f; }
    float lifetime() const {
        return tree() ? 10.f+2.f*std::abs(spin) : kind==Cargo::Infantry ? 3.8f : 5.6f-2.f*weight();
    }
    bool done() const { return age>=lifetime(); }
    float fall() const { return ease(age/(tree() ? .45f+.38f*std::abs(spin) : .32f)); }
    float sink() const { return ease((age/lifetime()-.64f)/.36f); }
    bool valid() const {
        return kind<=Cargo::Vehicle && std::abs(at.x)<=1.e6f && std::abs(at.y)<=1.e6f &&
            std::abs(z)<=1.e5f && std::abs(heading)<=1000 && extent>0 && extent<=500 &&
            std::abs(spin)<=1 && velocity.norm2()<1.e6f && age>=0 && age<=13;
    }
    // A trickle at a bank and standing water beyond the flood are not enough
    // to uproot anything. Once afloat, inertia can carry a piece into an eddy.
    static bool catches(const Field::Current &c,float base,Cargo type) {
        return c.wet() && c.z>base+(type==Cargo::Tree ? 2.f : .2f) &&
               c.velocity.norm2()>(type==Cargo::Tree ? 64.f : 4.f);
    }
    void release(const Field::Current &water,unsigned id) {
        const unsigned hash=id*2654435761u;
        spin=(hash&1 ? 1.f : -1.f)*(.25f+.75f*((hash>>16)/65535.f));
        velocity=water.velocity*(tree()?.07f:.23f);
        if(tree()) heading=std::atan2(water.velocity.y,water.velocity.x)+.72f*spin;
    }

    // A soft contact between two floating chassis. Only their drift
    // velocities change. The normal bank check still owns all translation.
    void deflect(Drift &other,float dt) {
        if(kind!=Cargo::Vehicle || other.kind!=Cargo::Vehicle || !(dt>0)) return;
        const Vec delta=at-other.at;
        const float span=.98f*(extent+other.extent);
        if(delta.norm2()>=span*span || std::abs(z-other.z)>span*.45f) return;
        const Vec axis=delta.unit({1,0});
        const float penetration=span-std::sqrt(delta.norm2());
        const float closing=(other.velocity-velocity).dot(axis);
        const float floating=1.f-(std::max)(sink(),other.sink());
        const float impulse=std::clamp(7.f*penetration+closing,0.f,60.f)
            *(1.f-std::exp(-dt*12.f))*floating;
        const float share=(1.f+other.weight())/(2.f+weight()+other.weight());
        velocity=velocity+axis*(share*impulse);
        other.velocity=other.velocity-axis*((1.f-share)*impulse);
    }

    // The local flow turns the trunk, slews a wreck and rolls a body. Integrate
    // in game seconds, with a bound on travel per step even at low frame rates.
    template<class Sample>
    void advance(float dt,Sample sample) {
        if(!(dt>0) || done()) return;
        if(dt>=lifetime()-age) {age=lifetime();return;}
        const int steps=(std::max)(1,int(std::ceil(dt*30.f)));
        const float h=dt/steps;
        for(int i=0;i<steps;++i) {
            age+=h;
            const auto c=sample(at);
            const float heft=weight();
            // Crowns catch different amounts of water. Do not advect a
            // planted row as a single raft, even on a straight channel.
            const float sway=std::sin(age*1.27f+spin*5.f);
            const float drag=tree() ? fall()*(.65f+.52f*std::abs(spin)) : .94f-.38f*heft;
            const float cross=tree() ? spin*(.17f+.13f*sway) : .06f*spin;
            const Vec target=(c.velocity+c.velocity.left()*cross)*drag;
            velocity=velocity+(target-velocity)*(1.f-std::exp(-h*(tree()?5.f:3.6f-1.6f*heft)));
            const Vec next=at+velocity*h;
            const auto ahead=sample(next);
            if(ahead.wet()) at=next;
            else velocity=velocity*std::exp(-h*12.f);
            const auto &water=ahead.wet()?ahead:c;
            if(water.wet()) {
                // A short easing of the initial lift keeps the foot planted
                // while the front curls over it. Follow the moving surface after.
                const float lift=tree()?ease(age/.36f):ease(age/.21f);
                z=mix(z,water.z,1.f-std::exp(-h*(4.f+26.f*lift)));
            }
            if(tree()) {
                const Vec axis{std::cos(heading),std::sin(heading)};
                const Vec flow=velocity.unit(axis);
                heading+=(axis.left().dot(flow)*.94f+spin*.58f+.48f*sway)*h;
            } else {
                heading+=spin*(kind==Cargo::Infantry ? 1.1f : .89f-.46f*heft)*h;
            }
        }
    }
};
}
