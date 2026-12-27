#include "PreRTS.h"
#include "GameClient/WaterInteractions.h"
#include "Common/GlobalData.h"
#include "Common/LogicThread.h"
#include "Common/ModManager.h"
#include "Common/Snapshot.h"
#include "Common/ThingTemplate.h"
#include "Common/Xfer.h"
#include "GameClient/Drawable.h"
#include "GameClient/GameClient.h"
#include "GameClient/ObserverCamera.h"
#include "GameClient/ParticleSys.h"
#include "GameLogic/GameLogic.h"
#include "GameLogic/Locomotor.h"
#include "GameLogic/Module/AIUpdate.h"
#include "GameLogic/Module/BodyModule.h"
#include "GameLogic/Module/ContainModule.h"
#include "GameLogic/Module/HelicopterSlowDeathUpdate.h"
#include "GameLogic/Module/SlowDeathBehavior.h"
#include "GameLogic/Object.h"
#include "GameLogic/PartitionManager.h"
#include "GameLogic/TerrainLogic.h"
#include "Platform/FireSmokePolicy.h"
#include "Platform/ModernWaterBuild.h"
#include "Platform/NavalDestruction.h"
#include "Platform/WaterFoamParticlePolicy.h"
#include "Platform/WaterHullContact.h"

#include <cstdio>
#include <cstdlib>

namespace WaterInteractions {
namespace {
bool navalTrace() {
    static const bool active=std::getenv("ZH_NAVAL_TRACE")!=nullptr;
    return active;
}
// This block is optional and client-only. Do not serialize a GPU packet or a
// list of hazard owners. Their lifetimes already belong to the simulation.
struct State final : Snapshot {
    History history;
    VesselLosses losses;
    Breach breach;
    Breach::Flow outlet;
    int outletTick=-1;
    Frame next, current;
    struct Vent { Point at; int tick; };
    std::array<Vent,48> vents{};
    unsigned ventCount=0;
    int sprayTick=-1;
    unsigned sprayCount=0;
    // Timed fields can have many independent owners. Avoid repeating a
    // ring search every tick for stationary ones on dry land.
    struct Contact { Point origin,wet; float radius; int tick; bool found; };
    std::array<Contact,128> fields{};

    void crc(Xfer *) override {}
    void loadPostProcess() override {
        // The game has rebound saved object IDs to the new drawables by now.
        // Arm only the wreck's first particle setup, never a later model state.
        if(!enabled() || !TheGameLogic) return;
        for(unsigned i=0;i<losses.count;++i) {
            auto &v=losses.items[i];
            if(!v.hull || v.hullStart<0) continue;
            const auto *obj=TheGameLogic->findObjectByID(ObjectID(v.hull));
            if(obj && obj->getDrawable()) v.restoredDrawable=obj->getDrawable()->getID();
        }
    }
    void xfer(Xfer *x) override {
        const bool loading=x->getXferMode()==XFER_LOAD;
        if(loading) reset();
        XferVersion version=breach.start>=0 ? 4 : losses.count ? 3 : 1;
        x->xferVersion(&version,4);
        x->xferInt(&history.observer);
        x->xferInt(&history.tick);
        x->xferUnsignedInt(&history.count);
        if(history.count>History::Capacity || history.tick<0) throw XFER_INVALID_PARAMETERS;
        for(unsigned i=0;i<history.count;++i) {
            Pulse &p=history.pulses[i];
            UnsignedByte kind=p.kind;
            x->xferUnsignedByte(&kind);
            p.kind=Kind(kind);
            x->xferReal(&p.at.x);
            x->xferReal(&p.at.y);
            x->xferReal(&p.at.z);
            x->xferReal(&p.radius);
            x->xferInt(&p.start);
            UnsignedByte flags=(p.fallback?1:0)|(p.emitted?2:0);
            x->xferUnsignedByte(&flags);
            p.fallback=(flags&1)!=0;
            p.emitted=(flags&2)!=0;
            if(!p.valid() || p.start>history.tick || flags>3 ||
               std::abs(p.at.x)>1.e6f || std::abs(p.at.y)>1.e6f || std::abs(p.at.z)>1.e6f)
                throw XFER_INVALID_PARAMETERS;
        }
        if(version<2) return;
        x->xferUnsignedInt(&losses.count);
        if(losses.count>losses.items.size()) throw XFER_INVALID_PARAMETERS;
        for(unsigned i=0;i<losses.count;++i) {
            auto &v=losses.items[i];
            x->xferUnsignedInt(&v.ship);
            x->xferUnsignedInt(&v.hull);
            x->xferReal(&v.at.x);
            x->xferReal(&v.at.y);
            x->xferReal(&v.at.z);
            x->xferReal(&v.heading);
            x->xferReal(&v.halfLength);
            x->xferReal(&v.halfBeam);
            x->xferReal(&v.freeboard);
            x->xferReal(&v.draft);
            x->xferInt(&v.start);
            x->xferInt(&v.gone);
            if(version>=3) x->xferInt(&v.hullStart);
            UnsignedByte sub=v.submerged;
            x->xferUnsignedByte(&sub);
            v.submerged=sub!=0;
            if(sub>1 || !v.valid(history.tick)) throw XFER_INVALID_PARAMETERS;
            if(loading && navalTrace())
                std::fprintf(stderr,"naval-restore: tick=%d ship=%u hull=%u start=%d gone=%d\n",
                    history.tick,v.ship,v.hull,v.start,v.gone);
        }
        if(version<4) return;
        x->xferReal(&breach.x);
        x->xferReal(&breach.y);
        x->xferReal(&breach.heading);
        x->xferReal(&breach.halfWidth);
        x->xferReal(&breach.probe);
        x->xferInt(&breach.start);
        if(!breach.valid(history.tick)) throw XFER_INVALID_PARAMETERS;
    }
};

State &state() {
    static State s;
    return s;
}

bool trace() {
    static const bool active=std::getenv("ZH_WATER_INTERACTIONS_TRACE")!=nullptr;
    return active;
}
bool visible(Point p) {
    const Coord3D at={p.x,p.y,p.z};
    return ThePartitionManager && ThePartitionManager->getShroudStatusForPlayer(
        TheObserverCamera.getShroudPlayerIndex(),&at)==CELLSHROUD_CLEAR;
}

// Look for a surface within the actual footprint. Keep the centre for the
// shader so a beach explosion radiates outwards from the bomb, while spray
// and steam originate on a wet part of that footprint.
bool bankContact(Point center,float radius,Point &wet) {
    static constexpr float d=.70710678f;
    static constexpr float directions[][2]={{1,0},{-1,0},{0,1},{0,-1},{d,d},{d,-d},{-d,d},{-d,-d}};
    const int steps=std::clamp(int(std::ceil(radius/12.f)),1,6);
    for(int i=1;i<=steps;++i) {
        const float reach=radius*i/steps;
        for(const auto &dir:directions) {
            wet.x=center.x+reach*dir[0];
            wet.y=center.y+reach*dir[1];
            if(TheTerrainLogic->isUnderwater(wet.x,wet.y,&wet.z)) return true;
        }
    }
    return false;
}

bool contact(Point center,float radius,Point &wet) {
    wet=center;
    return TheTerrainLogic->isUnderwater(wet.x,wet.y,&wet.z) || bankContact(center,radius,wet);
}

bool fieldContact(unsigned owner,Point center,float radius,Point &wet) {
    auto &s=state();
    auto &entry=s.fields[owner%s.fields.size()];
    const int now=s.history.tick;
    if(entry.radius==radius && entry.origin.x==center.x && entry.origin.y==center.y &&
       now-entry.tick<.25f*LOGICFRAMES_PER_GAME_SECOND_REAL) {
        if(!entry.found) return false;
        wet=entry.wet;
        // A floodgate or moving water grid may have changed the level.
        if(TheTerrainLogic->isUnderwater(wet.x,wet.y,&wet.z)) return true;
    }
    wet=center;
    const bool found=bankContact(center,radius,wet);
    entry={center,wet,radius,now,found};
    return found;
}

void emit(Point wet,float scale,float velocity,bool steam) {
    auto &s=state();
    if(s.sprayCount>=12 || !TheParticleSystemManager || !visible(wet)) return;
    if(steam) {
        for(unsigned i=0;i<s.ventCount;++i)
            if(distance2(s.vents[i].at,wet)<16*16 && std::abs(s.vents[i].at.z-wet.z)<3) return;
        if(s.ventCount==s.vents.size()) return;
        s.vents[s.ventCount++]={wet,s.history.tick};
    }
    const char *name=steam ? FireSmokePolicy::SteamTemplate : "WaterSplashThrow";
    auto *tmpl=TheParticleSystemManager->findTemplate(name);
    if(!tmpl) return;
    auto *sys=TheParticleSystemManager->createParticleSystem(tmpl,FALSE);
    if(!sys) return;
    ++s.sprayCount;
    const Coord3D at={wet.x,wet.y,wet.z+.2f},v={velocity,velocity,velocity};
    sys->setPosition(&at);
    sys->setSizeMultiplier(scale);
    sys->setVelocityMultiplier(&v);
    sys->setSaveable(FALSE);
    if(!steam) {
        // WaterSplashThrow grows for its entire life. Use a short falling
        // column here, leaving the long-lived white water to the surface.
        // Edit only this instance and keep the template's game-time units.
        auto &life=sys->m_lifetime.raw();
        const float span=life.getMaximumValue();
        const float limit=18.f+6.f*scale;
        if(span>limit) {
            const float factor=limit/span;
            life.setRange(life.getMinimumValue()*factor,limit,life.getDistributionType());
            for(auto &key:sys->m_alphaKey)
                key.frame.setRaw(unsigned(key.frame.raw()*factor+.5f));
        }
    }
    const auto &sun=TheGlobalData->m_terrainLighting[TheGlobalData->m_timeOfDay][0];
    const float brightness=std::clamp(.3f*(sun.ambient.red+sun.diffuse.red)+
        .59f*(sun.ambient.green+sun.diffuse.green)+.11f*(sun.ambient.blue+sun.diffuse.blue),.12f,1.f);
    for(int i=0;i<MAX_KEYFRAMES;++i) {
        auto &c=sys->m_colorKey[i].color;
        c.red*=brightness; c.green*=brightness; c.blue*=brightness;
    }
}

void throwSpray(const Pulse &p) {
    Point wet;
    if(!contact(p.at,p.radius,wet) || std::abs(wet.z-p.at.z)>2) return;
    if(p.kind==Heat) {
        emit(wet,std::clamp(p.radius*.13f,1.1f,2.4f),1.25f,true);
        return;
    }
    if(!TheGlobalData->m_waterSplashes) return;
    const float scale=std::clamp(.24f+p.radius*.013f,.3f,2.1f);
    emit(wet,scale,.65f+scale*.65f,false);
    if(p.radius<90) return;
    // A broad blast throws a broken crown, not one map-sized particle.
    const float reach=(std::min)(p.radius*.32f,51.f);
    for(int i=0;i<7;++i) {
        const float a=2.4f*i+.31f*p.start;
        const float r=reach*(.62f+.38f*(i%3)*.5f);
        Point at{p.at.x+r*std::cos(a),p.at.y+r*std::sin(a),0};
        if(TheTerrainLogic->isUnderwater(at.x,at.y,&at.z) && std::abs(at.z-p.at.z)<2)
            emit(at,scale*(.48f+i*.042f),scale*(.75f+i*.055f),false);
    }
}

History &historyAt(int tick) {
    auto &h=state().history;
    const int viewer=TheObserverCamera.getShroudPlayerIndex();
    if(h.observer!=viewer || tick<h.tick) reset();
    if(h.tick!=tick) h.advance(tick,viewer,LOGICFRAMES_PER_GAME_SECOND_REAL);
    return h;
}

void beginLoss(VesselLoss v) {
    if(!enabled() || !TheGameLogic || !visible(v.at)) return;
    auto &s=state();
    const float rate=LOGICFRAMES_PER_GAME_SECOND_REAL;
    v.start=int(TheGameLogic->getFrame());
    historyAt(v.start);
    if(!s.losses.add(v)) return;
    // The existing weapon and the hull share a pressure wave where possible.
    // A submerged loss releases air, without an above-water explosion.
    if(!v.submerged) s.history.add({v.at,v.wave(false),v.start,Pressure,true},rate);
    if(navalTrace())
        std::fprintf(stderr,"naval-start: tick=%d ship=%u x=%.1f y=%.1f z=%.1f length=%.1f beam=%.1f deck=%.1f sub=%d rate=%g\n",
            v.start,v.ship,v.at.x,v.at.y,v.at.z,2*v.halfLength,2*v.halfBeam,v.freeboard,int(v.submerged),rate);
}

bool sinking(const Object &object) {
    for(auto **m=object.getBehaviorModules();*m;++m) {
        const auto *death=(*m)->getSlowDeathBehaviorInterface();
        UnsignedInt left=0;
        Bool active=FALSE;
        if(death && death->getSinkForDraw(left,active)) return active;
    }
    return false;
}

void updateLosses(State &s,int now,float rate,Frame *picture) {
    unsigned n=0;
    for(unsigned i=0;i<s.losses.count;++i) {
        auto &v=s.losses.items[i];
        if(!v.alive(now,rate)) continue;
        const Object *object=TheGameLogic->findObjectByID(ObjectID(v.hull ? v.hull : v.ship));
        const bool present=object && !object->isDestroyed();
        float immersion=0,fall=0;
        if(present) {
            const auto &p=*object->getPosition();
            if(v.gone<0) {
                v.at.x=p.x;
                v.at.y=p.y;
                v.heading=object->getOrientation();
            }
            immersion=v.descent(p.z,sinking(*object));
            if(!v.hull && !v.submerged && std::abs(p.z-v.at.z)<v.freeboard) {
                static const NameKeyType falling=NAMEKEY("HelicopterSlowDeathBehavior");
                const auto *death=static_cast<const HelicopterSlowDeathBehavior *>(object->findUpdateModule(falling));
                if(death) fall=v.pendingFall(now,rate,death->pendingImpactDeadlineForDraw());
            }
        }
        // Never follow a moving wreck through fog, onto dry land or down
        // a different water layer. No off-camera particle or delayed burst.
        float level=0;
        if(!visible(v.at) || !TheTerrainLogic->isUnderwater(v.at.x,v.at.y,&level) ||
           std::abs(level-v.at.z)>2.f) continue;
        if(v.advance(now,rate,present,immersion)) {
            if(!v.submerged) s.history.add({v.at,v.wave(true),now,Pressure,true},rate);
            if(navalTrace())
                std::fprintf(stderr,"naval-final: tick=%d ship=%u age=%.3f immersion=%.3f\n",
                    now,v.ship,v.age(now,rate),immersion);
        }
        if(picture) v.draw(*picture,now,rate,immersion,fall);
        if(navalTrace() && (now%15==0 || now==v.start))
            std::fprintf(stderr,"naval-frame: tick=%d ship=%u hull=%u z=%.3f immersion=%.3f tail=%.3f list=%u rate=%g fall=%.3f\n",
                now,v.ship,v.hull,present ? object->getPosition()->z : -999.f,
                immersion,v.tail(now,rate),picture ? picture->listCount : 0u,rate,fall);
        s.losses.items[n++]=v;
    }
    s.losses.count=n;
}

bool advanceWater(State &s,int now,float rate,Frame *picture) {
    if(!enabled() || !TheTerrainLogic || !ThePartitionManager) {
        if(s.history.tick>=0) reset();
        return false;
    }
    const int viewer=TheObserverCamera.getShroudPlayerIndex();
    if(s.history.observer!=viewer || now<s.history.tick) reset();
    s.history.advance(now,viewer,rate);
    if(picture) {
        picture->count=picture->steamCount=picture->listCount=0;
        picture->flow=s.breach.start<0 && s.outletTick==now ? s.outlet : s.breach.sample(now,rate,[](float x,float y,float &z) {
            return TheTerrainLogic->isUnderwater(x,y,&z);
        });
    }
    if(s.losses.count) updateLosses(s,now,rate,picture);
    return true;
}
} // namespace

bool enabled() {
    return ZH_VULKAN_WATER && TheGlobalData && !TheGlobalData->m_classicGraphics &&
           TheGlobalData->m_waterStyle!=0 && !TheGlobalData->m_headless;
}
void reset() {
    auto &s=state();
    s.history={};
    s.losses={};
    s.breach={};
    s.outletTick=-1;
    s.next=s.current={};
    s.ventCount=s.sprayCount=0;
    s.sprayTick=-1;
    s.fields={};
}
Snapshot *snapshot() { return &state(); }
bool empty() { return !state().history.count && !state().losses.count && state().breach.start<0; }
const Frame &published() {return state().current;}

unsigned takeWreckEmitterAge(unsigned drawable) {
    auto &s=state();
    return s.losses.takeEmitterAge(drawable,s.history.tick);
}

void resumeWreckEmitter(ParticleSystem &system,unsigned age) {
    if(!age || system.isSystemForever()) return;
    WreckEmitterTime time{system.getInitialDelayLeft(),system.getSystemLifetimeLeft()};
    time.elapse(age);
    system.setInitialDelay(time.delay);
    system.setSystemLifetime(time.life);
    if(navalTrace())
        std::fprintf(stderr,"naval-emitter: age=%u delay=%u remaining=%u\n",age,time.delay,time.life);
}

WaterFoamParticlePolicy::Vessel vesselRole(const Object &object) {
    using WaterFoamParticlePolicy::Vessel;
    const auto *ai=object.getAI();
    const auto surfaces=ai ? ai->getLocomotorSet().getValidSurfaces() : NO_SURFACES;
    // Scripted ships with no locomotor can still declare hull ripples.
    if(surfaces==NO_SURFACES) return Vessel::SurfaceShip;
    const auto *loco=ai->getCurLocomotor();
    if(!loco || loco->getAppearance()!=LOCO_HOVER ||
       (loco->getBehaviorZ()!=Z_SURFACE_RELATIVE_HEIGHT && loco->getBehaviorZ()!=Z_FIXED_SURFACE_RELATIVE_HEIGHT) ||
       !(loco->getPreferredHeight()>0 && loco->getPreferredHeight()<=WaterHullContact::MaxHoverHeight))
        return Vessel::Surface;
    const auto *contain=object.getContain();
    return WaterFoamParticlePolicy::HoverRole(surfaces==LOCOMOTORSURFACE_WATER,
        surfaces==(LOCOMOTORSURFACE_GROUND|LOCOMOTORSURFACE_WATER),object.isKindOf(KINDOF_BOAT),
        object.isKindOf(KINDOF_TRANSPORT),contain ? contain->getContainMax() : 0);
}

void damBreak(const Object &dam,bool fromSave) {
    if(!enabled() || !TheGameLogic) return;
    int start=int(TheGameLogic->getFrame());
    if(fromSave) {
        const auto *body=dam.getBodyModule();
        if(!body || body->getDamageState()!=BODY_RUBBLE || state().breach.start>=0) return;
        // Use the old save's last hit time instead of restarting the surge.
        // If that timestamp was unset, use the age of the match.
        const auto last=body->getLastDamageTimestamp();
        start=last<=TheGameLogic->getFrame() ? int(last) : 0;
    }
    const auto &p=*dam.getPosition();
    const auto &g=dam.getGeometryInfo();
    const float width=std::clamp(g.getMajorRadius(),12.f,500.f);
    const float probe=std::clamp((std::max)(1.75f*g.getMinorRadius(),.32f*width),8.f,500.f);
    const Breach breach{p.x,p.y,dam.getOrientation(),width,probe,start};
    LogicThread::callAfterTick([breach] {
        if(!enabled() || !TheGameLogic || !visible({breach.x,breach.y,0})) return;
        historyAt(int(TheGameLogic->getFrame()));
        state().breach=breach;
    });
}

// Keep ferries and ships in the naval destruction path even when a dam
// catches them. Amphibious ground vehicles in a ford are still ground units.
static bool isVessel(const Object &object) {
    if(object.isKindOf(KINDOF_BOAT) || object.isKindOf(KINDOF_AIRCRAFT_CARRIER)) return true;
    const bool transport=object.isKindOf(KINDOF_TRANSPORT);
    if(!transport && !object.isKindOf(KINDOF_VEHICLE)) return false;
    const auto *ai=object.getAI();
    return ai && (ai->getLocomotorSet().getValidSurfaces()==LOCOMOTORSURFACE_WATER ||
        (transport && vesselRole(object)==WaterFoamParticlePolicy::Vessel::LandingCraft));
}

void flooded(const Object &object) {
    if(!enabled() || !TheGlobalData->m_floodPhysics || !TheGameClient || object.isContained() ||
       object.isKindOf(KINDOF_STRUCTURE) || object.isKindOf(KINDOF_BRIDGE) ||
       object.isKindOf(KINDOF_AIRCRAFT) || object.isKindOf(KINDOF_HULK) ||
       object.isKindOf(KINDOF_PROJECTILE) || object.isKindOf(KINDOF_PARACHUTE) ||
       object.isKindOf(KINDOF_MINE) || object.isKindOf(KINDOF_DEMOTRAP)) return;
    if(object.isKindOf(KINDOF_VEHICLE) || object.isKindOf(KINDOF_INFANTRY)) {
        // FLOODED is also set on immune units. Check the actual outcome of
        // the existing damage call, never the visual condition or water depth.
        if(!object.isEffectivelyDead() || isVessel(object)) return;
    } else {
        // Only topplable tree props. Client-only trees use the terrain batch.
        static const NameKeyType topple=NAMEKEY("ToppleUpdate");
        if(!object.isKindOf(KINDOF_SHRUBBERY) || !object.findUpdateModule(topple)) return;
    }
    auto *draw=object.getDrawable();
    if(!draw) return;
    const Coord3D at=*object.getPosition();
    const Real heading=object.getOrientation();
    draw->doClientWork([draw,at,heading] {
        TheGameClient->floodedDrawable(draw,at,heading);
    },Drawable::WORK_BEFORE_STATES);
}

void vesselDeath(const Object &ship) {
    if(!enabled() || !TheTerrainLogic || !TheGameLogic || ship.isContained() ||
       ship.isKindOf(KINDOF_HULK) || ship.isKindOf(KINDOF_PROJECTILE) ||
       ship.isKindOf(KINDOF_AIRCRAFT) || ship.isKindOf(KINDOF_INFANTRY) ||
       ship.isKindOf(KINDOF_MINE) || ship.isKindOf(KINDOF_DEMOTRAP) || !isVessel(ship)) return;
    using namespace WaterFoamParticlePolicy;
    const bool boat=ship.isKindOf(KINDOF_BOAT) || ship.isKindOf(KINDOF_AIRCRAFT_CARRIER);
    const auto &p=*ship.getPosition();
    VesselLoss v;
    v.at={p.x,p.y,p.z};
    if(!TheTerrainLogic->isUnderwater(p.x,p.y,&v.at.z) || p.z>v.at.z+12.f ||
       (p.z>v.at.z && TheTerrainLogic->findBridgeAt(&p))) return;
    const auto *draw=ship.getDrawable();
    if(!draw || draw->isDrawableEffectivelyHidden() || draw->getStealthLook()==STEALTHLOOK_INVISIBLE) return;
    const auto &g=ship.getGeometryInfo();
    v.ship=ship.getID();
    v.heading=ship.getOrientation();
    v.size(g.getMajorRadius(),g.getMinorRadius(),g.getMaxHeightAbovePosition());
    v.submerged=p.z<v.at.z-(std::max)(4.f,v.freeboard) ||
        VesselFor(Mods::current().replaceWaterOverlays(true),boat,
            ship.testStatus(OBJECT_STATUS_STEALTHED),ship.getTemplate()->getName().str())==Vessel::Submerged;
    LogicThread::callAfterTick([v]{beginLoss(v);});
}

void vesselWreck(const Object &source,const Object &replacement) {
    if(!enabled() || !(source.isKindOf(KINDOF_BOAT) || source.isKindOf(KINDOF_VEHICLE) ||
       source.isKindOf(KINDOF_TRANSPORT) || source.isKindOf(KINDOF_AIRCRAFT_CARRIER) ||
       source.isKindOf(KINDOF_HULK))) return;
    // Some INIs start the KindOf list with NONE, which ends parsing before
    // BOAT and HULK. A floating, dying shell still identifies itself by its
    // modules. Never take a launched weapon, crew or unrelated debris.
    if(!replacement.isKindOf(KINDOF_HULK)) {
        static const NameKeyType floats=NAMEKEY("FloatUpdate");
        if(!replacement.findUpdateModule(floats) || replacement.isKindOf(KINDOF_VEHICLE)) return;
        bool slowDeath=false;
        for(auto **m=replacement.getBehaviorModules();*m;++m)
            if((*m)->getSlowDeathBehaviorInterface()) {slowDeath=true;break;}
        if(!slowDeath) return;
    }
    const unsigned parent=source.getID(),wreck=replacement.getID();
    // Use the actual creator, never the nearest object on a crowded coast.
    LogicThread::callAfterTick([parent,wreck]{
        if(TheGameLogic && state().losses.link(parent,wreck,int(TheGameLogic->getFrame())) && navalTrace())
            std::fprintf(stderr,"naval-bind: tick=%d parent=%u hull=%u\n",int(TheGameLogic->getFrame()),parent,wreck);
    });
}

bool damOutlet(ParticleSystem &system,const Coord3D &at,float level) {
    if(!enabled() || !TheGameLogic || std::abs(at.z-level)>16.f) return false;
    const auto id=system.getAttachedDrawable()!=INVALID_DRAWABLE_ID
        ? system.getAttachedDrawableObjectForDraw() : system.getAttachedObject();
    if(id==INVALID_ID) return false;
    const auto *dam=TheGameLogic->findObjectByID(id);
    if(!dam || !visible({at.x,at.y,level})) return false;
    const int tick=int(TheGameLogic->getFrame());
    historyAt(tick);
    auto &s=state();
    // A previous damage state's decal can finish fading after its emitter
    // is gone. It must not restart the flow or cover the new spillway.
    if(system.isDestroyed() || s.breach.start>=0) return true;
    const auto &p=*dam->getPosition();
    float dx=-std::sin(dam->getOrientation()),dy=std::cos(dam->getOrientation());
    if((at.x-p.x)*dx+(at.y-p.y)*dy<0) {dx=-dx;dy=-dy;}
    const float width=std::clamp(.5f*dam->getGeometryInfo().getMajorRadius(),12.f,250.f);
    s.outlet={{at.x,at.y,level},dx,dy,width,tick/LOGICFRAMES_PER_GAME_SECOND_REAL,1.f,true};
    s.outletTick=tick;
    return true;
}

bool debrisSplash(const Coord3D &at) {
    if(!enabled() || !TheTerrainLogic || !TheGameLogic) return false;
    Point p{at.x,at.y,0};
    if(!TheTerrainLogic->isUnderwater(p.x,p.y,&p.z) || std::abs(at.z-p.z)>5.f || !visible(p)) return false;
    const int tick=int(TheGameLogic->getFrame());
    // The effect list already emits a spray column at this contact.
    return historyAt(tick).add({p,46.f,tick,Debris,false,true},LOGICFRAMES_PER_GAME_SECOND_REAL);
}

void hit(const Coord3D &at,const VegetationEffects::Hit &hit,bool fallback) {
    if(hit.timedFlame || !enabled() || !TheTerrainLogic || !TheGameLogic || !(hit.radius>0)) return;
    const bool heat=VegetationEffects::flame(hit.effect);
    const Kind kind=hit.effect==VegetationEffects::Effect::Off ? Disabled : heat ? Heat : Pressure;
    float radius=heat ? hit.radius : (std::max)(hit.wave,hit.scar>0 ? hit.scar*1.35f : hit.radius);
    radius=(std::min)(radius,300.f);
    const int tick=int(TheGameLogic->getFrame());
    Pulse p{{at.x,at.y,at.z},radius,tick,kind,fallback};
    if(!p.valid() || !visible(p.at)) return;
    Point wet;
    if(!contact(p.at,radius,wet) || !visible(wet)) return;
    if(at.z>wet.z && TheTerrainLogic->findBridgeAt(&at)) return;
    if(fallback && at.z>wet.z+10) return;
    p.at.z=wet.z;
    if(historyAt(tick).add(p,LOGICFRAMES_PER_GAME_SECOND_REAL) && trace())
        std::fprintf(stderr,"water-hit: tick=%d kind=%u x=%.1f y=%.1f z=%.1f radius=%.1f fx=%d\n",
            tick,unsigned(kind),at.x,at.y,p.at.z,radius,int(fallback));
}

void advanceUndrawnTick() {
    auto &s=state();
    if(!s.losses.count || !TheGameLogic) return;
    // Keep the crossing time and pressure pulse on the simulation clock.
    // Leave the published packet and particle emission to the next picture.
    advanceWater(s,int(TheGameLogic->getFrame()),LOGICFRAMES_PER_GAME_SECOND_REAL,nullptr);
}

void beginFields(int now) {
    auto &s=state();
    const float fps=LOGICFRAMES_PER_GAME_SECOND_REAL;
    if(!advanceWater(s,now,fps,&s.next)) return;
    if(s.sprayTick!=now) {s.sprayCount=0;s.sprayTick=now;}
    unsigned n=0;
    for(unsigned i=0;i<s.ventCount;++i)
        if(now-s.vents[i].tick<.36f*fps) s.vents[n++]=s.vents[i];
    s.ventCount=n;
    for(unsigned i=0;i<s.history.count;++i) {
        auto &p=s.history.pulses[i];
        if(p.kind==Disabled || !visible(p.at)) continue;
        const float age=(now-p.start)/fps;
        if(!p.emitted) {
            if(age<.32f) throwSpray(p);
            p.emitted=true;
        }
        const float amount=s.history.visualStrength(i,fps);
        s.next.add({p.at,p.reach(),amount,age,p.lifetime(),p.kind});
        if(p.kind==Heat) {
            Point wet;
            if(contact(p.at,p.radius,wet) && visible(wet))
                s.next.vent(wet,std::clamp(p.radius*.65f,8.f,16.f),1.f-age/p.lifetime());
        }
    }
}

void field(const Coord3D &at,const VegetationEffects::Hit &hit,int born,int expires,
           unsigned owner,bool underwater,float level) {
    using VegetationEffects::Effect;
    auto &s=state();
    const int now=s.history.tick;
    if(!enabled() || now<born || now>=expires || !(hit.radius>=4 && hit.radius<=300)) return;
    Kind kind;
    switch(hit.effect) {
        case Effect::Poison: kind=Poison; break;
        case Effect::Beta: kind=Beta; break;
        case Effect::Gamma: kind=Gamma; break;
        case Effect::Radiation: kind=Radiation; break;
        case Effect::Flame:
        case Effect::BlueFlame: kind=Heat; break;
        default: return;
    }
    Point wet{at.x,at.y,level};
    if(!underwater && !fieldContact(owner,{at.x,at.y,at.z},hit.radius,wet)) return;
    if(!visible(wet)) return;
    const float rate=LOGICFRAMES_PER_GAME_SECOND_REAL;
    const float age=(now-born)/rate;
    const float left=(expires-now)/rate;
    const float strength=kind==Heat ? 1.f : (std::min)({1.f,age*1.6f,left*1.5f});
    s.next.add({{at.x,at.y,wet.z},hit.radius,strength,age,0,kind});
    if(kind==Heat || (kind==Radiation && age<1.6f)) {
        const float amount=kind==Heat ? (std::min)({1.f,age*5.f,left*3.f}) : (1.f-age/1.6f);
        s.next.vent(wet,kind==Heat ? 10.f : 25.f,amount);
        // Phase secondary wisps with the owner's age, even on the first
        // frame after a load. An empty emitter cache must not cause a burst.
        const int interval=(std::max)(1,int(std::ceil(.38f*rate)));
        if((now-born)%interval==0)
            emit(wet,kind==Heat ? 1.45f : 2.4f,1.15f,true);
    }
    if(trace() && now%30==0)
        std::fprintf(stderr,"water-field: tick=%d kind=%u x=%.1f y=%.1f radius=%.1f born=%d expires=%d\n",
            now,unsigned(kind),at.x,at.y,hit.radius,born,expires);
}

void publish() {
    auto &s=state();
    s.next.prepareCrests();
    s.current=s.next;
    if(trace() && s.history.tick>=0 && s.history.tick%15==0)
        std::fprintf(stderr,"water-frame: tick=%d count=%u pulses=%u steam=%u spray=%u flow=%.2f upper=%.2f\n",
            s.history.tick,s.current.count,s.history.count,s.ventCount,s.sprayCount,
            s.current.flow.strength,s.current.flow.at.z);
}
} // namespace WaterInteractions
