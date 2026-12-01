#ifndef INDUCTION_SCR_EXPERIMENT_H
#define INDUCTION_SCR_EXPERIMENT_H

#include "induction_single_phase_experiment.h"

enum { SCR_STEPS_PER_CYCLE = 480, SCR_STEPS_PER_SECOND = 28800 };
#define SCR_DT (1.0/SCR_STEPS_PER_SECOND)
#define SCR_INERTIA .002 /* kg m^2 */
#define SCR_DRAG .0015 /* Nm/(rad/s) */
#define SCR_TOOTH_PEAK 5.0 /* Nm */
#define SCR_TOOTH_DUTY .25 /* fraction of each tooth pitch in the cut */

static inline SimmySinglePhaseParams ScrMotor(void) {
  SimmySinglePhaseParams p = SinglePhaseMotor();
  p.polePairs = 1;
  return p;
}

/* Gate train from alpha to the end of each voltage half-cycle, not an
 * instruction to interrupt an SCR that is already carrying winding current. */
static inline int ScrGate(int step, int firingDegrees) {
  const int half = SCR_STEPS_PER_CYCLE/2;
  if (180*(step%half + .5) < firingDegrees*half) return 0;
  return (step/half)%2 == 0 ? 1 : -1;
}

static inline double ScrToothTorque(double shaftRadians) {
  double phase = shaftRadians/SINGLE_PHASE_PI; /* one pitch per half turn */
  phase -= floor(phase);
  if (phase >= SCR_TOOTH_DUTY) return 0;
  return SCR_TOOTH_PEAK*.5*(1-cos(2*SINGLE_PHASE_PI*phase/SCR_TOOTH_DUTY));
}

typedef struct {
  SimmySinglePhaseScrState electrical;
  SimmyChainParams chain;
  SimmyChainState shaft;
} ScrTrial;

static inline ScrTrial ScrTrialInit(void) {
  ScrTrial t = {.chain={.bodyCount=1}};
  t.chain.bodies[0].inertia = SCR_INERTIA*SINGLE_PHASE_RAD_PER_COUNT/
      (SINGLE_PHASE_CHAIN_TICK*SINGLE_PHASE_CHAIN_TICK);
  t.chain.bodies[0].friction = SCR_DRAG*SINGLE_PHASE_RAD_PER_COUNT/SINGLE_PHASE_CHAIN_TICK;
  SimmySinglePhaseScrInit(&t.electrical);
  SimmyChainInit(&t.shaft, &t.chain);
  t.shaft.bodies[0].velocity = 3500*(2*SINGLE_PHASE_PI/60)*
      SINGLE_PHASE_CHAIN_TICK/SINGLE_PHASE_RAD_PER_COUNT;
  return t;
}

static inline double ScrSpeed(const ScrTrial *t) {
  return t->shaft.bodies[0].velocity*SINGLE_PHASE_RAD_PER_COUNT/SINGLE_PHASE_CHAIN_TICK;
}

static inline double ScrMains(int step, double offset) {
  return SinglePhaseMains((step%SCR_STEPS_PER_CYCLE + offset)*SCR_DT);
}

static inline double ScrCutTorque(const ScrTrial *t) {
  return ScrToothTorque(t->shaft.bodies[0].position*SINGLE_PHASE_RAD_PER_COUNT);
}

static inline void ScrTrialStep(ScrTrial *t, const SimmySinglePhaseParams *p,
                                int step, int alpha, double brake) {
  double speed = ScrSpeed(t);
  double torque = SimmySinglePhaseScrStep(&t->electrical, p, ScrMains(step, .5), speed,
                                          ScrGate(step, alpha), SCR_DT);
  /* Smooth braking near zero; the bit cannot drive the shaft. */
  torque -= brake*fmax(-1, fmin(1, speed));
  SimmyChainStepDt(&t->shaft, &t->chain, torque, SCR_DT/SINGLE_PHASE_CHAIN_TICK);
}

#endif
