#ifndef INDUCTION_SINGLE_PHASE_EXPERIMENT_H
#define INDUCTION_SINGLE_PHASE_EXPERIMENT_H

#include "simmy.h"
#include "simmy_induction_single_phase.h"
#include <math.h>

#define SINGLE_PHASE_PI 3.14159265358979323846
#define SINGLE_PHASE_HZ 60.0
#define SINGLE_PHASE_RMS_V 120.0
#define SINGLE_PHASE_CUTOUT_FRACTION .75
#define SINGLE_PHASE_CHAIN_TICK .001
#define SINGLE_PHASE_RAD_PER_COUNT .001
#define SINGLE_PHASE_INERTIA .02 /* kg m^2 */

static inline SimmySinglePhaseParams SinglePhaseMotor(void) {
  return (SimmySinglePhaseParams){.polePairs=2, .statorResistance={3, 6},
      .statorLeakageInductance={.01, .015}, .rotorResistance=2,
      .rotorLeakageInductance=.01, .magnetizingInductance=.18,
      .auxiliaryTurnsRatio=1.2, .startCapacitance=100e-6};
}

typedef struct {
  SimmySinglePhaseParams motor;
  SimmySinglePhaseState electrical;
  SimmyChainParams chain;
  SimmyChainState shaft;
  double cutoutFraction, recloseFraction;
  int cutoutRequested;
} SinglePhaseTrial;

static inline SinglePhaseTrial SinglePhaseTrialInit(int startEnabled) {
  SinglePhaseTrial t = {.motor=SinglePhaseMotor(), .chain={.bodyCount=1},
                        .cutoutFraction=SINGLE_PHASE_CUTOUT_FRACTION};
  t.chain.bodies[0].inertia = SINGLE_PHASE_INERTIA*SINGLE_PHASE_RAD_PER_COUNT/
      (SINGLE_PHASE_CHAIN_TICK*SINGLE_PHASE_CHAIN_TICK);
  t.chain.bodies[0].friction = .008*SINGLE_PHASE_RAD_PER_COUNT/
      SINGLE_PHASE_CHAIN_TICK; /* B=.008 Nm/(rad/s) */
  SimmySinglePhaseInit(&t.electrical, startEnabled);
  SimmyChainInit(&t.shaft, &t.chain);
  return t;
}

static inline double SinglePhaseSpeed(const SinglePhaseTrial *t) {
  return t->shaft.bodies[0].velocity*SINGLE_PHASE_RAD_PER_COUNT/SINGLE_PHASE_CHAIN_TICK;
}

static inline double SinglePhaseMains(double time) {
  return sqrt(2.0)*SINGLE_PHASE_RMS_V*sin(2*SINGLE_PHASE_PI*SINGLE_PHASE_HZ*time);
}

static inline void SinglePhaseTrialStep(SinglePhaseTrial *t, double time, double dt,
                                        double brakeNm) {
  double speed = SinglePhaseSpeed(t);
  double fraction = fabs(speed)*t->motor.polePairs/(2*SINGLE_PHASE_PI*SINGLE_PHASE_HZ);
  if (t->electrical.auxiliaryClosed) {
    if (fraction >= t->cutoutFraction) t->cutoutRequested = 1;
  } else if (t->recloseFraction > 0 && fraction <= t->recloseFraction) {
    SimmySinglePhaseCloseAuxiliary(&t->electrical, &t->motor);
    t->cutoutRequested = 0;
  }
  double torque = SimmySinglePhaseStep(&t->electrical, &t->motor,
      SinglePhaseMains(time + dt*.5), speed, t->cutoutRequested, dt);
  /* Oppose motion without a discontinuity at zero speed. */
  torque -= brakeNm*fmax(-1, fmin(1, speed));
  SimmyChainStepDt(&t->shaft, &t->chain, torque, dt/SINGLE_PHASE_CHAIN_TICK);
}

#endif
