#ifndef SIMMY_INDUCTION_SINGLE_PHASE_H
#define SIMMY_INDUCTION_SINGLE_PHASE_H

/* Linear cage motor with a main winding and a capacitor-start auxiliary
 * winding, 90 electrical degrees apart. All quantities are in SI units. */
enum { SIMMY_INDUCTION_MAIN, SIMMY_INDUCTION_AUX };

typedef struct {
  int polePairs;
  double statorResistance[2], statorLeakageInductance[2]; /* main, auxiliary */
  double rotorResistance, rotorLeakageInductance, magnetizingInductance;
  double auxiliaryTurnsRatio; /* main winding is the rotor reference */
  double startCapacitance;
} SimmySinglePhaseParams;

typedef struct {
  double statorFlux[2], rotorFlux[2];
  double capacitorVoltage;
  int auxiliaryClosed, mainClosed;
} SimmySinglePhaseState;

typedef struct {
  double windingCurrent[2], rotorCurrent[2];
  double lineCurrent, torque, magneticEnergy;
} SimmySinglePhaseOutput;

int SimmySinglePhaseParamsValid(const SimmySinglePhaseParams *params);
void SimmySinglePhaseInit(SimmySinglePhaseState *state, int auxiliaryClosed);
/* Reconnects at zero winding current; retains the isolated capacitor charge. */
void SimmySinglePhaseCloseAuxiliary(SimmySinglePhaseState *state,
                                    const SimmySinglePhaseParams *params);
void SimmySinglePhaseEvaluate(const SimmySinglePhaseState *state,
                              const SimmySinglePhaseParams *params,
                              SimmySinglePhaseOutput *output);

/* Holds line voltage and mechanical speed over dtSeconds > 0. Returns
 * interval-average torque. With requestCutout set, the branch opens at the
 * first auxiliary-current zero resolved by the step. Keep requesting until
 * it opens. Use valid params and steps small enough to
 * resolve the electrical dynamics and bracket individual zero crossings. */
double SimmySinglePhaseStep(SimmySinglePhaseState *state, const SimmySinglePhaseParams *params,
                            double lineVoltage, double mechanicalSpeedRadSec,
                            int requestCutout, double dtSeconds);

/* A pair of ideal inverse-parallel SCRs in series with the main winding.
 * The auxiliary winding stays open. Initialize here, not with the direct
 * mains initializer above. The nested motor can be read with Evaluate. */
typedef struct {
  SimmySinglePhaseState motor;
  int conducting; /* +1 positive current, -1 negative current, 0 open */
} SimmySinglePhaseScrState;

void SimmySinglePhaseScrInit(SimmySinglePhaseScrState *state);
/* gate = +1 or -1 admits that SCR when forward biased; 0 admits neither.
 * A latched SCR ignores the gate until current zero. Holds gate, voltage
 * and speed over the step. Returns interval-average motor torque. */
double SimmySinglePhaseScrStep(SimmySinglePhaseScrState *state,
                               const SimmySinglePhaseParams *params, double lineVoltage,
                               double mechanicalSpeedRadSec, int gate, double dtSeconds);

#endif
