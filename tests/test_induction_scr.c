#include "../examples/induction_scr_experiment.h"
#include <assert.h>
#include <stdio.h>

static double Current(const SimmySinglePhaseScrState *s, const SimmySinglePhaseParams *p) {
  SimmySinglePhaseOutput o;
  SimmySinglePhaseEvaluate(&s->motor, p, &o);
  return o.lineCurrent;
}

static void TestCommutation(void) {
  SimmySinglePhaseParams p = ScrMotor();
  SimmySinglePhaseScrState s;
  SimmySinglePhaseScrInit(&s);
  SimmySinglePhaseScrStep(&s, &p, 100, 0, 0, SCR_DT);
  SimmySinglePhaseScrStep(&s, &p, 100, 0, -1, SCR_DT);
  assert(!s.conducting && Current(&s, &p) == 0);
  for (int i = 0; i < 8; i++) SimmySinglePhaseScrStep(&s, &p, 100, 0, 1, SCR_DT);
  assert(s.conducting == 1 && Current(&s, &p) > 0);
  /* An opposite gate and reverse line voltage do not interrupt current. */
  SimmySinglePhaseScrStep(&s, &p, -100, 0, -1, SCR_DT);
  assert(s.conducting == 1 && Current(&s, &p) > 0);
  SimmySinglePhaseScrState next = s;
  for (int i = 0; i < 20 && s.conducting; i++)
    SimmySinglePhaseScrStep(&s, &p, -100, 0, 0, SCR_DT);
  assert(!s.conducting && !s.motor.mainClosed && Current(&s, &p) == 0);
  assert(fabs(s.motor.rotorFlux[0]) > 1e-6);
  for (int i = 0; i < 20 && next.conducting == 1; i++)
    SimmySinglePhaseScrStep(&next, &p, -100, 0, -1, SCR_DT);
  assert(next.conducting == -1 && Current(&next, &p) < 0);
}

typedef struct { double rms, torque; } Cycle;

static Cycle Measure(int alpha, int refinement) {
  SimmySinglePhaseParams p = ScrMotor();
  SimmySinglePhaseScrState s;
  SimmySinglePhaseScrInit(&s);
  SimmySinglePhaseState direct;
  SimmySinglePhaseInit(&direct, 0);
  int samples = refinement*SCR_STEPS_PER_CYCLE;
  const double dt = SCR_DT/refinement;
  double sumI2 = 0, sumTorque = 0, maxError = 0;
  int off = 0;
  for (int i = 0; i < 48*samples; i++) {
    double v = SinglePhaseMains((i%samples+.5)*dt);
    double speed = 100*SINGLE_PHASE_PI;
    double torque = SimmySinglePhaseScrStep(&s, &p, v, speed, ScrGate(i/refinement, alpha), dt);
    double current = Current(&s, &p);
    assert(current*s.conducting >= 0);
    if (!alpha) SimmySinglePhaseStep(&direct, &p, v, speed, 0, dt);
    if (i < 47*samples) continue;
    if (!s.conducting) {
      assert(current == 0 && !s.motor.mainClosed);
      off++;
    }
    if (!alpha) {
      SimmySinglePhaseOutput o;
      SimmySinglePhaseEvaluate(&direct, &p, &o);
      maxError = fmax(maxError, fabs(o.lineCurrent-current));
    }
    sumI2 += current*current;
    sumTorque += torque;
  }
  if (alpha) assert(off > 0);
  else assert(maxError < .01);
  return (Cycle){sqrt(sumI2/samples), sumTorque/samples};
}

static void TestCut(void) {
  SimmySinglePhaseParams p = ScrMotor();
  ScrTrial full = ScrTrialInit(), delayed = ScrTrialInit();
  double peakAngle = SCR_TOOTH_DUTY*.5*SINGLE_PHASE_PI;
  assert(fabs(ScrToothTorque(peakAngle)-SCR_TOOTH_PEAK) < 1e-12);
  assert(fabs(ScrToothTorque(peakAngle+SINGLE_PHASE_PI)-SCR_TOOTH_PEAK) < 1e-12);
  assert(ScrToothTorque(SINGLE_PHASE_PI*.5) == 0);
  double fullI2 = 0, delayedI2 = 0;
  for (int i = 0; i < 3*SCR_STEPS_PER_SECOND; i++) {
    int cut = i >= SCR_STEPS_PER_SECOND;
    ScrTrialStep(&full, &p, i, 0, cut ? ScrCutTorque(&full) : 0);
    ScrTrialStep(&delayed, &p, i, cut ? 60 : 0, cut ? ScrCutTorque(&delayed) : 0);
    if (i >= 5*SCR_STEPS_PER_SECOND/2) {
      double a = Current(&full.electrical, &p), b = Current(&delayed.electrical, &p);
      fullI2 += a*a;
      delayedI2 += b*b;
    }
  }
  assert(ScrSpeed(&full) > 340 && ScrSpeed(&delayed) < 200);
  assert(delayedI2 > 2*fullI2);
}

int main(void) {
  TestCommutation();
  Cycle full = Measure(0, 1), delayed = Measure(60, 1), fine = Measure(60, 2);
  assert(delayed.torque < .9*full.torque && delayed.rms < .95*full.rms);
  assert(fabs(fine.rms-delayed.rms) < .01 && fabs(fine.torque-delayed.torque) < .005);
  TestCut();
  puts("Single-phase SCR tests passed.");
  return 0;
}
