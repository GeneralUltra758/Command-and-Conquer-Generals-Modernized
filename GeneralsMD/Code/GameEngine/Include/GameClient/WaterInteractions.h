#pragma once
#include "Platform/VegetationEffects.h"
#include "Platform/WaterInteractions.h"

class Snapshot;
class Object;
class ParticleSystem;
struct Coord3D;
namespace WaterFoamParticlePolicy { enum class Vessel; }

namespace WaterInteractions {
bool enabled();
void reset();
Snapshot *snapshot();
bool empty();

// Shared by the hull renderer and the death path for low-hover landing craft.
WaterFoamParticlePolicy::Vessel vesselRole(const Object &object);
unsigned takeWreckEmitterAge(unsigned drawable);
void resumeWreckEmitter(ParticleSystem &system,unsigned age);

// Logic entry points copy the object's dimensions and defer all client work.
void damBreak(const Object &dam,bool fromSave=false);
void flooded(const Object &object);
void vesselDeath(const Object &ship);
void vesselWreck(const Object &parent,const Object &wreck);

// Call only at the client read barrier or in an after-tick callback.
bool damOutlet(ParticleSystem &system,const Coord3D &at,float level);
bool debrisSplash(const Coord3D &at);
void hit(const Coord3D &at,const VegetationEffects::Hit &hit,bool fallback=false);
void advanceUndrawnTick();
void beginFields(int now);
void field(const Coord3D &at,const VegetationEffects::Hit &hit,int born,int expires,
           unsigned owner,bool underwater,float level);
void publish();
const Frame &published();
}
