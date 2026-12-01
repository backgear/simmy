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
  *s = (SimmySinglePhaseState){.auxiliaryClosed = !!auxiliaryClosed, .mainClosed = 1};
}

static double WindingCurrent(const SimmySinglePhaseState *s, const Inductance *l, int k) {
  return (l->lr*s->statorFlux[k] - l->mutual[k]*s->rotorFlux[k])/l->determinant[k];
}

static SimmySinglePhaseOutput Evaluate(const SimmySinglePhaseState *s, const Inductance *l,
                                       int polePairs) {
  SimmySinglePhaseOutput o = {0};
  for (int k = 0; k < 2; k++) {
    if (!(k == MAIN ? s->mainClosed : s->auxiliaryClosed)) {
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
  if (s->mainClosed)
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
static void ConstrainWinding(SimmySinglePhaseState *s, const Inductance *l, int axis) {
  s->statorFlux[axis] = l->mutual[axis]/l->lr*s->rotorFlux[axis];
}

void SimmySinglePhaseCloseAuxiliary(SimmySinglePhaseState *s, const SimmySinglePhaseParams *p) {
  if (s->auxiliaryClosed) return;
  Inductance l = WindingInductance(p);
  ConstrainWinding(s, &l, AUX);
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
  if (!s->mainClosed) ConstrainWinding(s, &in->l, MAIN);
  if (!s->auxiliaryClosed) ConstrainWinding(s, &in->l, AUX);
  return (t[0] + 2*t[1] + 2*t[2] + t[3])/6;
}

/* Locate a current zero bracketed by the start and end of a closed step. */
static double CrossingTime(const SimmySinglePhaseState *s, const Interval *in,
                           int axis, int direction, double dt) {
  double lo = 0, hi = dt;
  for (int i = 0; i < 32; i++) {
    double mid = (lo + hi)*.5;
    SimmySinglePhaseState trial = *s;
    Integrate(&trial, in, mid);
    if (direction*WindingCurrent(&trial, &in->l, axis) > 0) lo = mid;
    else hi = mid;
  }
  return hi;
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
  double crossing = dt;
  if (stop != 0) {
    crossing = CrossingTime(s, &in, AUX, start > 0 ? 1 : -1, dt);
    torque = Integrate(s, &in, crossing);
  } else {
    *s = end;
  }
  s->auxiliaryClosed = 0;
  ConstrainWinding(s, &in.l, AUX);
  double after = Integrate(s, &in, dt-crossing);
  double fraction = crossing/dt;
  return fraction*torque + (1-fraction)*after;
}

void SimmySinglePhaseScrInit(SimmySinglePhaseScrState *s) {
  *s = (SimmySinglePhaseScrState){0};
}

static void FireScr(SimmySinglePhaseScrState *s, const Interval *in, int gate) {
  if (!gate) return;
  double unused;
  SimmySinglePhaseState d = Derivative(&s->motor, in, &unused);
  double induced = in->l.mutual[MAIN]/in->l.lr*d.rotorFlux[MAIN];
  if (gate*(in->lineVoltage-induced) > 0) {
    s->motor.mainClosed = 1;
    s->conducting = gate;
  }
}

double SimmySinglePhaseScrStep(SimmySinglePhaseScrState *s, const SimmySinglePhaseParams *p,
                               double voltage, double speed, int gate, double dt) {
  Interval in = {p, WindingInductance(p), voltage, p->polePairs*speed};
  if (!s->conducting) FireScr(s, &in, gate);
  if (!s->conducting) return Integrate(&s->motor, &in, dt);

  int direction = s->conducting;
  SimmySinglePhaseState end = s->motor;
  double torque = Integrate(&end, &in, dt);
  double stop = WindingCurrent(&end, &in.l, MAIN);
  if (direction*stop > 0) {
    s->motor = end;
    return torque;
  }
  double crossing = dt;
  if (stop != 0) {
    crossing = CrossingTime(&s->motor, &in, MAIN, direction, dt);
    torque = Integrate(&s->motor, &in, crossing);
  } else {
    s->motor = end;
  }
  s->conducting = 0;
  s->motor.mainClosed = 0;
  ConstrainWinding(&s->motor, &in.l, MAIN);
  if (crossing == dt) return torque;

  /* The next SCR may already be gated when the previous current ends. */
  if (gate != direction) FireScr(s, &in, gate);
  double after = Integrate(&s->motor, &in, dt-crossing);
  double fraction = crossing/dt;
  return fraction*torque + (1-fraction)*after;
}
