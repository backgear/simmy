#include "induction_single_phase_experiment.h"
#include <stdio.h>
#include <string.h>

#define STEPS_PER_SECOND 48000
#define STEPS_PER_CYCLE 800 /* 60 Hz */
static const double dt = 1.0/STEPS_PER_SECOND;

static void Trace(const char *name, SinglePhaseTrial t, int seconds, double loadedBrake) {
  double speedHistory[STEPS_PER_CYCLE] = {0};
  for (int i = 0; i <= seconds*STEPS_PER_SECOND; i++) {
    double brake = i >= 2*STEPS_PER_SECOND ? loadedBrake : 0;
    SimmySinglePhaseOutput o;
    SimmySinglePhaseEvaluate(&t.electrical, &t.motor, &o);
    double shaftAngle = t.shaft.bodies[0].position*SINGLE_PHASE_RAD_PER_COUNT;
    /* This winding orientation starts in the negative direction. Measure
     * rotor lag behind the synchronous field component in that direction. */
    double slipAngle = 360*SINGLE_PHASE_HZ*i*dt +
                       t.motor.polePairs*shaftAngle*180/SINGLE_PHASE_PI;
    double speed = SinglePhaseSpeed(&t);
    int slot = i % STEPS_PER_CYCLE;
    /* J*d(omega)/dt averages net shaft torque, including drag and brake.
     * Report it positive in the running direction of this motor. */
    double netTorque = i >= STEPS_PER_CYCLE
        ? SINGLE_PHASE_INERTIA*(speedHistory[slot]-speed)*SINGLE_PHASE_HZ : NAN;
    speedHistory[slot] = speed;
    double capacitorCharge = 1000*t.motor.startCapacitance*t.electrical.capacitorVoltage;
    printf("%s,%.9f,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%d,%.9g,%.9g,%.9g,%.9g\n",
           name, i*dt, speed*60/(2*SINGLE_PHASE_PI), o.torque, brake,
           o.windingCurrent[SIMMY_INDUCTION_MAIN], o.windingCurrent[SIMMY_INDUCTION_AUX],
           o.lineCurrent, t.cutoutRequested, t.electrical.auxiliaryClosed, slipAngle, netTorque,
           capacitorCharge, SinglePhaseMains(i*dt));
    if (i < seconds*STEPS_PER_SECOND) SinglePhaseTrialStep(&t, i*dt, dt, brake);
  }
}

/* Extract the 60 Hz fundamentals over the last whole cycle at locked rotor.
 * For i = A*sin(wt + phi), atan2(cosine projection, sine projection) is phi. */
static void CapacitorSweep(void) {
  const int values[] = {40, 60, 80, 100, 120, 150, 180, 220, 270, 330, 470};
  const int steps = 120*STEPS_PER_CYCLE;
  puts("cap_uf,aux_lead_deg,mean_torque_nm,main_rms_a,aux_rms_a,line_rms_a");
  for (size_t k = 0; k < sizeof values/sizeof values[0]; k++) {
    SimmySinglePhaseParams p = SinglePhaseMotor();
    p.startCapacitance = values[k]*1e-6;
    SimmySinglePhaseState s;
    SimmySinglePhaseInit(&s, 1);
    double sine[2] = {0}, cosine[2] = {0}, squares[3] = {0}, torque = 0;
    for (int i = 0; i < steps; i++) {
      double average = SimmySinglePhaseStep(&s, &p, SinglePhaseMains((i+.5)*dt), 0, 0, dt);
      if (i < steps-STEPS_PER_CYCLE) continue;
      SimmySinglePhaseOutput o;
      SimmySinglePhaseEvaluate(&s, &p, &o);
      double phase = 2*SINGLE_PHASE_PI*((i+1)%STEPS_PER_CYCLE)/STEPS_PER_CYCLE;
      for (int axis = 0; axis < 2; axis++) {
        double current = o.windingCurrent[axis];
        sine[axis] += current*sin(phase);
        cosine[axis] += current*cos(phase);
        squares[axis] += current*current;
      }
      squares[2] += o.lineCurrent*o.lineCurrent;
      torque += average;
    }
    double lead = atan2(cosine[SIMMY_INDUCTION_AUX], sine[SIMMY_INDUCTION_AUX]) -
                  atan2(cosine[SIMMY_INDUCTION_MAIN], sine[SIMMY_INDUCTION_MAIN]);
    printf("%d,%.9g,%.9g,%.9g,%.9g,%.9g\n", values[k],
           remainder(lead*180/SINGLE_PHASE_PI, 360), torque/STEPS_PER_CYCLE,
           sqrt(squares[0]/STEPS_PER_CYCLE), sqrt(squares[1]/STEPS_PER_CYCLE),
           sqrt(squares[2]/STEPS_PER_CYCLE));
  }
}

int main(int argc, char **argv) {
  const char *mode = argc == 2 ? argv[1] : "startup";
  if (argc <= 2 && !strcmp(mode, "capacitor")) {
    CapacitorSweep();
    return 0;
  }
  if (argc > 2 || (strcmp(mode, "startup") && strcmp(mode, "threshold") && strcmp(mode, "load"))) {
    fprintf(stderr, "usage: %s [startup|threshold|load|capacitor]\n", argv[0]);
    return 2;
  }
  puts("case,time_s,shaft_rpm,torque_nm,brake_nm,main_a,aux_a,line_a,cutout_requested,aux_closed,"
       "slip_angle_deg,net_torque_cycle_nm,cap_charge_mc,mains_v");
  if (!strcmp(mode, "startup")) {
    Trace("capacitor start", SinglePhaseTrialInit(1), 2, 0);
    Trace("main only", SinglePhaseTrialInit(0), 2, 0);
  } else if (!strcmp(mode, "threshold")) {
    for (int pct = 60; pct <= 90; pct += 15) {
      SinglePhaseTrial t = SinglePhaseTrialInit(1);
      t.cutoutFraction = pct/100.0;
      char name[16];
      snprintf(name, sizeof name, "%d%%", pct);
      Trace(name, t, 2, 0);
    }
  } else {
    const int brakes[] = {1, 3, 4};
    for (size_t i = 0; i < sizeof brakes/sizeof brakes[0]; i++) {
      int brake = brakes[i];
      SinglePhaseTrial t = SinglePhaseTrialInit(1);
      t.recloseFraction = .65;
      char name[16];
      snprintf(name, sizeof name, "%d Nm", brake);
      Trace(name, t, 5, brake);
    }
    Trace("3 Nm (no reclose)", SinglePhaseTrialInit(1), 5, 3);
  }
  return 0;
}
