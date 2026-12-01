# Single-phase induction: start winding and cutout

The main winding draws current at rest, but in a symmetric motor it produces
no starting torque. The auxiliary winding sits 90 electrical degrees away.
A series capacitor shifts its current relative to the main current, producing
starting torque. Once the rotor is moving, the main winding can keep it
running under a modest load. For voltage control after startup, see the
[SCR phase-control example](induction-scr.md).

## Run the demo

From the repository root (the plotter needs Matplotlib):

```sh
make -j$(nproc) examples
for mode in startup threshold load capacitor; do
    build/induction_single_phase "$mode" > "build/single_phase_$mode.csv"
    python3 examples/plot_induction_single_phase.py "$mode" \
        "build/single_phase_$mode.csv" "build/single_phase_$mode.png"
done
```

The illustrative motor has four poles, runs on 120 V RMS at 60 Hz, and uses
100 µF unless the experiment varies it. Synchronous speed is 1,800 rpm.
The plots show speed magnitude; the CSV keeps the sign set by the winding
orientation. In a trace, switch state belongs to the end of the previous
step. The first sample showing a new state is within one step of the event.

### Start with and without the auxiliary winding

The normal run opens the switch at about **1.198 s**, after passing the
75% speed threshold. Auxiliary current falls to zero at the switch event;
line current then equals main current. By 2 s the motor is near 1,731 rpm.
With the auxiliary winding open from power-on, current flows but the shaft
stays at rest.

![Startup speed, torque and currents around cutout](../plots/single_phase_startup.png)

### Sweep the centrifugal cutout speed

Request cutout at 60%, 75%, and 90% of synchronous speed. The branch stays
connected until the next auxiliary-current zero, so it opens slightly above
the requested speed on these accelerating runs. The three openings occur
at 1.039, 1.198, and 1.333 s. This sweep isolates the first opening; it does
not allow a reclose.

![Shaft speed and switch state at three cutout thresholds](../plots/single_phase_threshold.png)

### Apply enough load to reconnect the start winding

At 2 s, apply a sustained brake. Here the switch requests opening at
1,350 rpm and recloses at 1,170 rpm. Separate thresholds keep small speed
fluctuations from toggling the switch at a single setpoint.

- **1 Nm:** The motor slows but stays above the reclose threshold.
- **3 Nm:** The shaft slows to the reclose threshold at about 2.606 s.
  With the auxiliary winding back in circuit, it accelerates and cuts out
  again at about 3.265 s, **with the same brake still applied**. It repeats
  the cycle; the main winding alone cannot hold speed above the reclose
  threshold at this load. The no-reclose trace shows the result of leaving
  the start branch open under the same brake.
- **4 Nm:** Reclosing does not bring the shaft back to cutout speed during
  the five-second run. Reconnecting the start winding is not a guarantee
  of recovery.

An induction motor normally runs with slip, so its angle relative to the
synchronous field keeps drifting even when speed is steady. There is no
special slip angle at π. Instead, the second panel shows net shaft torque
(motor torque minus brake and drag), averaged over the preceding 60 Hz cycle.
Zero means steady speed, positive means the shaft is speeding up in the
running direction, and negative means it is slowing. Compare the positive
net torque after reclose at 3 Nm with the no-reclose case, which slows to
near standstill. Near-zero net torque alone does not distinguish running
from stalled; read it alongside the speed panel.

In the reclose close-up, each dashed curve shows the rolling RMS current
over the preceding 60 Hz cycle, computed from the full-rate samples. The
strip below shows signed capacitor charge (`Q = C*Vc`) on the same time
axis. It stays at about −20.6 mC while the branch is open. After reclose,
its slope follows auxiliary current (`dQ/dt = i_aux`): positive current
raises the plotted charge, and negative current lowers it. The gray trace
shows the 60 Hz mains voltage on the right-hand axis for phase reference.

![Shaft speed, net torque, switch state and reclose current under a sustained brake](../plots/single_phase_load.png)

### Sweep the start capacitor

Hold the shaft at zero and leave the branch connected for 120 mains cycles.
Over the final cycle, measure the phase of each winding's 60 Hz current
fundamental, mean torque, and RMS currents. This keeps speed and slip from
confounding the capacitor comparison. A positive phase difference means the
auxiliary current leads the main current.

From 40 to 470 µF, the lead drops from about 138° to 26°. The largest mean
starting torque among the sampled values is at 180 µF, about 3.92 Nm at 81°
lead. The 150 µF sample is closer to 90° but produces less torque: changing
the capacitor changes both phase and current magnitude. The higher torque
also costs more line current: about 20.0 A RMS at 180 µF versus 12.0 A at 100
µF. These values describe the simulation, not a capacitor recommendation.

![Locked-rotor current phase, torque and RMS current versus capacitance](../plots/single_phase_capacitor.png)

## Implementation handoff

- `include/simmy_induction_single_phase.h` and
  `src/simmy_induction_single_phase.c` implement the electrical plant.
  It accepts one instantaneous line voltage and shaft speed per step and
  returns interval-average torque. The three-phase API and its Clarke
  scaling do not change.
- `examples/induction_single_phase_experiment.h` sets the motor and mains
  parameters, advances the mechanical chain, and applies the speed switch
  policy. `examples/induction_single_phase.c` picks the sweep values and
  writes the traces or the locked-rotor measurements.
- `tests/test_induction_single_phase.c` checks power balance, the locked-rotor
  phasor solution, cutout and reclose, and timestep refinement of startup.

The stator coordinates are physical winding axes, not Clarke coordinates.
For each axis `k`, let `n[k]` be the effective stator turns ratio relative to
the rotor reference (`1` for main), `M[k] = n[k]*Lm`,
`Ls[k] = Lleak[k] + n[k]^2*Lm`, and `Lr = LrLeak + Lm`. The resulting
flux-current relation is:

```text
psi_s[k] = Ls[k]*i_s[k] + M[k]*i_r[k]
psi_r[k] = M[k]*i_s[k] + Lr*i_r[k]
```

Both windings share the same mains voltage. The closed auxiliary branch
subtracts its series capacitor voltage (`dVc/dt = i_aux/C`). The cage rotor
uses the same speed coupling as the three-phase model. Torque is
`polePairs*(psi_r_aux*i_r_main - psi_r_main*i_r_aux)`; there is no `3/2`
Clarke factor. Line current is the instantaneous sum `i_main + i_aux`.

**At cutout, retain rotor flux, main flux and capacitor voltage.** At zero
auxiliary current the open constraint is already satisfied:
`psi_s_aux = M_aux*psi_r_aux/Lr`. After opening, the solver enforces that
constraint instead of prescribing an auxiliary voltage. Induced open-circuit
voltage can therefore exist without winding current. Setting auxiliary voltage
to zero would instead leave a path for induced current. Within the step that
contains the event, the solver bisects the current crossing, then integrates
the remainder with the branch open. Use steps short enough to resolve the
electrical dynamics and individual current crossings. On reclose, the
auxiliary current starts at zero and the capacitor retains its charge; there
is no discharge resistor in this circuit.

## Limits and next steps

This is an unsaturated, linear cage model with illustrative parameters, not
an identified motor. A real centrifugal switch need not wait for current
zero. The ideal switch does so here to show branch removal without inventing
what happens to interrupted inductive current. The model does not predict
contact arcing, switch voltage spikes, bounce, saturation, or winding
heating. Repeated reclose under load illustrates the dynamics, not safe
operation of a start winding. For a particular motor, identify winding and
rotor parameters from measurements; to predict cutout transients, add an
explicit path for current while the contacts open. Keep that circuit model
separate from the threshold policy.
