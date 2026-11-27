#include "simmy_induction_single_phase.h"
#include <math.h>

enum { MAIN = SIMMY_INDUCTION_MAIN, AUX = SIMMY_INDUCTION_AUX };

typedef struct {
  double lr, ls[2], mutual[2], determinant[2];
} Inductance;

static Inductance WindingInductance(const SimmySinglePhaseParams *p) {
  Inductance l = {.lr = p->rotorLeakageInductance + p->magnetizingInductance};
  for (int k = 0; k < 2; k++) {
    double n = k == MAIN ? 1 : p->auxiliaryTurnsRatio;
    double lm = n*n*p->magnetizingInductance;
    l.mutual[k] = n*p->magnetizingInductance;
    l.ls[k] = p->statorLeakageInductance[k] + lm;
    l.determinant[k] = p->statorLeakageInductance[k]*l.lr +
                       lm*p->rotorLeakageInductance;
  }
  return l;
}

static int Positive(double x) { return isfinite(x) && x > 0; }
static int Nonnegative(double x) { return isfinite(x) && x >= 0; }

int SimmySinglePhaseParamsValid(const SimmySinglePhaseParams *p) {
  if (p->polePairs <= 0 || !Nonnegative(p->rotorResistance) ||
      !Positive(p->rotorLeakageInductance) || !Positive(p->magnetizingInductance) ||
      !Positive(p->auxiliaryTurnsRatio) || !Positive(p->startCapacitance)) return 0;
  for (int k = 0; k < 2; k++) {
    if (!Nonnegative(p->statorResistance[k]) || !Positive(p->statorLeakageInductance[k]))
      return 0;
  }
  Inductance l = WindingInductance(p);
  return Positive(l.lr) && Positive(l.ls[MAIN]) && Positive(l.ls[AUX]) &&
         Positive(l.mutual[AUX]) && Positive(l.determinant[MAIN]) &&
         Positive(l.determinant[AUX]);
}

void SimmySinglePhaseInit(SimmySinglePhaseState *s, int auxiliaryClosed) {
  *s = (SimmySinglePhaseState){.auxiliaryClosed = !!auxiliaryClosed};
}

static double WindingCurrent(const SimmySinglePhaseState *s, const Inductance *l, int k) {
  return (l->lr*s->statorFlux[k] - l->mutual[k]*s->rotorFlux[k])/l->determinant[k];
}

static SimmySinglePhaseOutput Evaluate(const SimmySinglePhaseState *s, const Inductance *l,
                                       int polePairs) {
  SimmySinglePhaseOutput o = {0};
  for (int k = 0; k < 2; k++) {
    if (k == AUX && !s->auxiliaryClosed) {
      o.rotorCurrent[k] = s->rotorFlux[k]/l->lr;
    } else {
      o.windingCurrent[k] = WindingCurrent(s, l, k);
      o.rotorCurrent[k] = (l->ls[k]*s->rotorFlux[k] -
                           l->mutual[k]*s->statorFlux[k])/l->determinant[k];
    }
    o.magneticEnergy += .5*(s->statorFlux[k]*o.windingCurrent[k] +
                             s->rotorFlux[k]*o.rotorCurrent[k]);
  }
  o.lineCurrent = o.windingCurrent[MAIN] + o.windingCurrent[AUX];
  o.torque = polePairs*(s->rotorFlux[AUX]*o.rotorCurrent[MAIN] -
                        s->rotorFlux[MAIN]*o.rotorCurrent[AUX]);
  return o;
}

void SimmySinglePhaseEvaluate(const SimmySinglePhaseState *s, const SimmySinglePhaseParams *p,
                              SimmySinglePhaseOutput *o) {
  Inductance l = WindingInductance(p);
  *o = Evaluate(s, &l, p->polePairs);
}

typedef struct {
  const SimmySinglePhaseParams *p;
  Inductance l;
  double lineVoltage, electricalSpeed;
} Interval;

static SimmySinglePhaseState Derivative(const SimmySinglePhaseState *s, const Interval *in,
                                        double *torque) {
  const SimmySinglePhaseParams *p = in->p;
  SimmySinglePhaseOutput o = Evaluate(s, &in->l, p->polePairs);
  *torque = o.torque;
  SimmySinglePhaseState d = {0};
  d.rotorFlux[MAIN] = -p->rotorResistance*o.rotorCurrent[MAIN] -
                      in->electricalSpeed*s->rotorFlux[AUX];
  d.rotorFlux[AUX] = -p->rotorResistance*o.rotorCurrent[AUX] +
                     in->electricalSpeed*s->rotorFlux[MAIN];
  d.statorFlux[MAIN] = in->lineVoltage - p->statorResistance[MAIN]*o.windingCurrent[MAIN];
  if (s->auxiliaryClosed) {
    d.statorFlux[AUX] = in->lineVoltage - s->capacitorVoltage -
                        p->statorResistance[AUX]*o.windingCurrent[AUX];
    d.capacitorVoltage = o.windingCurrent[AUX]/p->startCapacitance;
  }
  return d;
}

static SimmySinglePhaseState Offset(SimmySinglePhaseState s, SimmySinglePhaseState d, double dt) {
  for (int k = 0; k < 2; k++) {
    s.statorFlux[k] += dt*d.statorFlux[k];
    s.rotorFlux[k] += dt*d.rotorFlux[k];
  }
  s.capacitorVoltage += dt*d.capacitorVoltage;
  return s;
}

/* The open winding follows the rotor flux; it has no independent state. */
static void ConstrainAuxiliary(SimmySinglePhaseState *s, const Inductance *l) {
  s->statorFlux[AUX] = l->mutual[AUX]/l->lr*s->rotorFlux[AUX];
}

void SimmySinglePhaseCloseAuxiliary(SimmySinglePhaseState *s, const SimmySinglePhaseParams *p) {
  if (s->auxiliaryClosed) return;
  Inductance l = WindingInductance(p);
  ConstrainAuxiliary(s, &l);
  s->auxiliaryClosed = 1;
}

static double Integrate(SimmySinglePhaseState *s, const Interval *in, double dt) {
  double t[4];
  SimmySinglePhaseState k1 = Derivative(s, in, &t[0]);
  SimmySinglePhaseState temp = Offset(*s, k1, dt*.5);
  SimmySinglePhaseState k2 = Derivative(&temp, in, &t[1]);
  temp = Offset(*s, k2, dt*.5);
  SimmySinglePhaseState k3 = Derivative(&temp, in, &t[2]);
  temp = Offset(*s, k3, dt);
  SimmySinglePhaseState k4 = Derivative(&temp, in, &t[3]);
  *s = Offset(*s, k1, dt/6);
  *s = Offset(*s, k2, dt/3);
  *s = Offset(*s, k3, dt/3);
  *s = Offset(*s, k4, dt/6);
  if (!s->auxiliaryClosed) ConstrainAuxiliary(s, &in->l);
  return (t[0] + 2*t[1] + 2*t[2] + t[3])/6;
}

double SimmySinglePhaseStep(SimmySinglePhaseState *s, const SimmySinglePhaseParams *p,
                            double voltage, double speed, int requestCutout, double dt) {
  Interval in = {p, WindingInductance(p), voltage, p->polePairs*speed};
  if (!s->auxiliaryClosed || !requestCutout) return Integrate(s, &in, dt);
  double start = WindingCurrent(s, &in.l, AUX);
  if (start == 0) {
    s->auxiliaryClosed = 0;
    return Integrate(s, &in, dt);
  }
  SimmySinglePhaseState end = *s;
  double torque = Integrate(&end, &in, dt);
  double stop = WindingCurrent(&end, &in.l, AUX);
  if (stop != 0 && (start > 0) == (stop > 0)) {
    *s = end;
    return torque;
  }
  double lo = 0, hi = dt;
  if (stop != 0) {
    for (int i = 0; i < 32; i++) {
      double mid = (lo + hi)*.5;
      SimmySinglePhaseState trial = *s;
      Integrate(&trial, &in, mid);
      double current = WindingCurrent(&trial, &in.l, AUX);
      if (current != 0 && (current > 0) == (start > 0)) lo = mid;
      else hi = mid;
    }
    torque = Integrate(s, &in, hi);
  } else {
    *s = end;
  }
  s->auxiliaryClosed = 0;
  ConstrainAuxiliary(s, &in.l);
  double after = Integrate(s, &in, dt-hi);
  double fraction = hi/dt;
  return fraction*torque + (1-fraction)*after;
}
