#include "../examples/induction_single_phase_experiment.h"
#include <assert.h>
#include <complex.h>
#include <stdio.h>

#define MAIN SIMMY_INDUCTION_MAIN
#define AUX SIMMY_INDUCTION_AUX

static void Near(double actual, double expected, double tolerance) {
  if (!(fabs(actual-expected) <= tolerance))
    fprintf(stderr, "got %.12g, expected %.12g (tolerance %.3g)\n", actual, expected, tolerance);
  assert(fabs(actual-expected) <= tolerance);
}

static double Energy(const SimmySinglePhaseState *s, const SimmySinglePhaseParams *p,
                     const SimmySinglePhaseOutput *o) {
  return o->magneticEnergy + .5*p->startCapacitance*s->capacitorVoltage*s->capacitorVoltage;
}

static void TestPowerBalance(void) {
  SimmySinglePhaseParams p = SinglePhaseMotor();
  assert(SimmySinglePhaseParamsValid(&p));
  p.startCapacitance = 0;
  assert(!SimmySinglePhaseParamsValid(&p));
  p = SinglePhaseMotor();
  p.statorLeakageInductance[AUX] = NAN;
  assert(!SimmySinglePhaseParamsValid(&p));
  p = SinglePhaseMotor();
  for (int closed = 0; closed <= 1; closed++) {
    SimmySinglePhaseState s;
    SimmySinglePhaseInit(&s, closed);
    const double speed = -100, voltage = 80, dt = 1e-7;
    for (int i = 0; i < 40; i++) SimmySinglePhaseStep(&s, &p, voltage, speed, 0, .0001);
    SimmySinglePhaseOutput before, after;
    SimmySinglePhaseEvaluate(&s, &p, &before);
    double e0 = Energy(&s, &p, &before);
    double torque = SimmySinglePhaseStep(&s, &p, voltage, speed, 0, dt);
    SimmySinglePhaseEvaluate(&s, &p, &after);
    double power = voltage*(before.lineCurrent+after.lineCurrent)*.5 - speed*torque;
    for (int k = 0; k < 2; k++) {
      double is0 = before.windingCurrent[k], is1 = after.windingCurrent[k];
      double ir0 = before.rotorCurrent[k], ir1 = after.rotorCurrent[k];
      power -= .5*(p.statorResistance[k]*(is0*is0+is1*is1) +
                   p.rotorResistance*(ir0*ir0+ir1*ir1));
    }
    Near((Energy(&s, &p, &after)-e0)/dt, power, 1e-5);
    Near(after.lineCurrent, after.windingCurrent[MAIN]+after.windingCurrent[AUX], 0);
  }
}

/* At locked rotor the axes decouple; the steady sinusoidal circuit can be
 * solved directly without integrating flux or capacitor voltage. */
static void TestLockedRotor(void) {
  SimmySinglePhaseParams p = SinglePhaseMotor();
  const double w = 2*SINGLE_PHASE_PI*SINGLE_PHASE_HZ;
  const double dt = 1/(800*SINGLE_PHASE_HZ);
  double complex zRotor = p.rotorResistance + I*w*(p.rotorLeakageInductance+p.magnetizingInductance);
  for (int cap = 60; cap <= 330; cap += 270) {
    p.startCapacitance = cap*1e-6;
    SimmySinglePhaseState s;
    SimmySinglePhaseInit(&s, 1);
    for (int j = 0; j < 120*800+200; j++)
      SimmySinglePhaseStep(&s, &p, SinglePhaseMains((j+.5)*dt), 0, 0, dt);
    SimmySinglePhaseOutput o;
    SimmySinglePhaseEvaluate(&s, &p, &o);
    double complex current[2];
    for (int k = 0; k < 2; k++) {
      double n = k == MAIN ? 1 : p.auxiliaryTurnsRatio;
      double wm = w*n*p.magnetizingInductance;
      double complex z = p.statorResistance[k] + wm*wm/zRotor +
          I*w*(p.statorLeakageInductance[k]+n*n*p.magnetizingInductance);
      if (k == AUX) z -= I/(w*p.startCapacitance);
      current[k] = sqrt(2.0)*SINGLE_PHASE_RMS_V/z;
      Near(o.windingCurrent[k], creal(current[k]), 3e-4);
    }
    double lead = carg(current[AUX]/current[MAIN])*180/SINGLE_PHASE_PI;
    assert(cap == 60 ? lead > 90 : lead < 45);
  }
}

static void TestCutoutAndReclose(void) {
  SimmySinglePhaseParams p = SinglePhaseMotor();
  SimmySinglePhaseState s;
  SimmySinglePhaseInit(&s, 1);
  const double dt = 1.0/48000;
  for (int i = 0; i < 60; i++) SimmySinglePhaseStep(&s, &p, 80, -100, 0, dt);
  SimmySinglePhaseOutput before, after;
  SimmySinglePhaseEvaluate(&s, &p, &before);
  assert(before.windingCurrent[AUX] > 1);
  for (int i = 0; i < 800; i++) {
    SimmySinglePhaseState unswitched = s;
    SimmySinglePhaseStep(&unswitched, &p, -80, -100, 0, dt);
    SimmySinglePhaseEvaluate(&unswitched, &p, &after);
    SimmySinglePhaseStep(&s, &p, -80, -100, 1, dt);
    if (after.windingCurrent[AUX] > 0) {
      assert(s.auxiliaryClosed);
      Near(s.capacitorVoltage, unswitched.capacitorVoltage, 0);
    } else {
      assert(!s.auxiliaryClosed);
      break;
    }
  }
  assert(!s.auxiliaryClosed);
  double chargeVoltage = s.capacitorVoltage;
  for (int i = 0; i < 100; i++) SimmySinglePhaseStep(&s, &p, 80, -100, 0, dt);
  SimmySinglePhaseEvaluate(&s, &p, &before);
  Near(before.windingCurrent[AUX], 0, 0);
  Near(before.lineCurrent, before.windingCurrent[MAIN], 0);
  Near(s.capacitorVoltage, chargeVoltage, 0);
  assert(fabs(s.statorFlux[AUX]) > 1e-4); /* rotor still induces auxiliary flux */
  SimmySinglePhaseCloseAuxiliary(&s, &p);
  SimmySinglePhaseEvaluate(&s, &p, &after);
  assert(s.auxiliaryClosed);
  Near(s.capacitorVoltage, chargeVoltage, 0);
  Near(after.windingCurrent[AUX], 0, 1e-12);
  Near(after.torque, before.torque, 1e-12);
}

static double TestStartup(int stepsPerSecond) {
  SinglePhaseTrial run = SinglePhaseTrialInit(1), stalled = SinglePhaseTrialInit(0);
  const double dt = 1.0/stepsPerSecond;
  double opened = 0;
  for (int i = 0; i < 2*stepsPerSecond; i++) {
    SinglePhaseTrialStep(&run, i*dt, dt, 0);
    SinglePhaseTrialStep(&stalled, i*dt, dt, 0);
    if (!opened && !run.electrical.auxiliaryClosed) opened = (i+1)*dt;
  }
  assert(opened > 1.19 && opened < 1.21);
  assert(fabs(SinglePhaseSpeed(&run)) > 170);
  Near(SinglePhaseSpeed(&stalled), 0, 0);
  SimmySinglePhaseOutput o;
  SimmySinglePhaseEvaluate(&stalled.electrical, &stalled.motor, &o);
  assert(fabs(o.lineCurrent) > 5);
  return opened;
}

static void TestLoadedReclose(void) {
  SinglePhaseTrial run = SinglePhaseTrialInit(1);
  run.recloseFraction = .65;
  const int stepsPerSecond = 48000;
  const double dt = 1.0/stepsPerSecond;
  int reopened = 0, reclosed = 0;
  for (int i = 0; i < 4*stepsPerSecond; i++) {
    double time = i*dt;
    int closed = run.electrical.auxiliaryClosed;
    SinglePhaseTrialStep(&run, time, dt, time >= 2 ? 3 : 0);
    if (time >= 2 && closed != run.electrical.auxiliaryClosed) {
      double rpm = fabs(SinglePhaseSpeed(&run))*60/(2*SINGLE_PHASE_PI);
      if (closed) {
        assert(reclosed);
        assert(rpm > 1340 && rpm < 1390);
        reopened = 1;
      } else {
        Near(rpm, 1170, 2);
        reclosed = 1;
      }
    }
  }
  assert(reclosed && reopened);
}

int main(void) {
  TestPowerBalance();
  TestLockedRotor();
  TestCutoutAndReclose();
  Near(TestStartup(24000), TestStartup(48000), .0002);
  TestLoadedReclose();
  puts("Single-phase induction tests passed.");
  return 0;
}
