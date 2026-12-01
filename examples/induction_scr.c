#include "induction_scr_experiment.h"
#include <stdio.h>
#include <string.h>

static const int firingAngles[] = {0, 30, 60, 90, 120};
static const double rpmToRadSec = 2*SINGLE_PHASE_PI/60;

static SimmySinglePhaseOutput Output(const SimmySinglePhaseScrState *s,
                                     const SimmySinglePhaseParams *p) {
  SimmySinglePhaseOutput out;
  SimmySinglePhaseEvaluate(&s->motor, p, &out);
  return out;
}

static void FixedSpeed(const SimmySinglePhaseParams *p, int alpha, int rpm) {
  enum { SETTLE = 60*SCR_STEPS_PER_CYCLE, MEASURE = 12*SCR_STEPS_PER_CYCLE };
  SimmySinglePhaseScrState s;
  SimmySinglePhaseScrInit(&s);
  double torque = 0, sumI2 = 0, peak = 0, power = 0;
  double speed = rpm*rpmToRadSec;
  for (int i = 0; i < SETTLE+MEASURE; i++) {
    double average = SimmySinglePhaseScrStep(&s, p, ScrMains(i, .5), speed,
                                             ScrGate(i, alpha), SCR_DT);
    if (i >= SETTLE) {
      double current = Output(&s, p).lineCurrent;
      torque += average;
      sumI2 += current*current;
      peak = fmax(peak, fabs(current));
      power += ScrMains(i+1, 0)*current;
    }
  }
  double rms = sqrt(sumI2/MEASURE);
  printf("%d,%d,%.9g,%.9g,%.9g,%.9g,%.9g\n", alpha, rpm, torque/MEASURE,
         rms, peak, power/MEASURE, rms ? power/(MEASURE*SINGLE_PHASE_RMS_V*rms) : 0);
}

static void CuttingTrial(const SimmySinglePhaseParams *p, int alpha) {
  enum { PREROLL = SCR_STEPS_PER_SECOND, CUT = 3*SCR_STEPS_PER_SECOND };
  ScrTrial t = ScrTrialInit();
  for (int i = 0; i <= PREROLL+CUT; i++) {
    double cutting = i >= PREROLL ? ScrCutTorque(&t) : 0;
    int firing = i >= PREROLL ? alpha : 0;
    if (i >= PREROLL) {
      SimmySinglePhaseOutput out = Output(&t.electrical, p);
      printf("%d,%.9f,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%d\n", alpha,
             (i-PREROLL)*SCR_DT, ScrSpeed(&t)/rpmToRadSec, out.torque, cutting,
             ScrMains(i, 0), out.lineCurrent, ScrGate(i, firing), t.electrical.conducting);
    }
    if (i < PREROLL+CUT) ScrTrialStep(&t, p, i, firing, cutting);
  }
}

int main(int argc, char **argv) {
  if (argc != 2 || (strcmp(argv[1], "curves") && strcmp(argv[1], "cut"))) {
    fprintf(stderr, "usage: %s curves|cut\n", argv[0]);
    return 2;
  }
  int curves = !strcmp(argv[1], "curves");
  SimmySinglePhaseParams p = ScrMotor();
  if (curves) puts("firing_deg,shaft_rpm,mean_torque_nm,line_rms_a,line_peak_a,input_w,true_pf");
  else puts("firing_deg,time_s,shaft_rpm,motor_nm,tooth_nm,mains_v,line_a,gate,scr");
  for (size_t i = 0; i < sizeof firingAngles/sizeof firingAngles[0]; i++) {
    if (curves) {
      for (int rpm = 0; rpm <= 3700; rpm += 50) FixedSpeed(&p, firingAngles[i], rpm);
    } else {
      CuttingTrial(&p, firingAngles[i]);
    }
  }
  return 0;
}
