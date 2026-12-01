# SCR phase control under a two-flute load

A voltage controller can draw less current at a given speed and still draw
more current in the actual cut. The difference is whether the shaft holds
its speed. This example measures both cases on the same single-phase cage
motor: first with the shaft held at each speed, then with the shaft free
under an intermittent load.

## Reproduce the plots

From the repository root (the plotter needs Matplotlib):

```sh
make -j$(nproc) examples
build/induction_scr curves > build/induction_scr_curves.csv
build/induction_scr cut > build/induction_scr_cut.csv
python3 examples/plot_induction_scr.py build/induction_scr_curves.csv \
    build/induction_scr_cut.csv build
```

The model uses 120 V RMS at 60 Hz and a two-pole rotor, so synchronous speed
is 3,600 rpm. The start winding stays open throughout. The cutting runs
begin already spinning; they are not tests of whether SCR control can start
this motor from rest. The model represents an induction motor with a
router-like load, not a typical handheld router with a universal motor.

## The gate picks the on time, not the off time

The two SCRs face in opposite directions and carry alternate polarities of
line current. On each voltage half-cycle, the controller waits the chosen
firing angle and then enables that direction until the next mains zero.
An SCR can turn on only when gated and forward biased. Once latched, it
stays on until **winding current** reaches zero, even if the mains voltage
has already changed sign or the other gate is now enabled.

![Motor and tooth torque, line current and voltage, gate windows and SCR conduction](../plots/induction_scr_commutation.png)

At 60° the firing delay is 2.78 ms after each mains zero. In the close-up,
compare the gray mains trace with the green conduction trace: current can
continue through the old SCR after the mains zero, then stop before the
next gate window. A gate window is permission to turn on, not a current
pulse of a prescribed width. The chopping changes the voltage waveform,
not the 60 Hz supply frequency.

## What changes at the same speed?

Hold the rotor at each speed, let the electrical transient decay, and
measure 12 mains cycles. The torque curve reports the available mean
motor torque at each speed, before subtracting drag or cutting load. The
CSV also reports peak current, real input power, and true power factor
(`mean(v*i)/(V_rms*I_rms)`, which includes waveform distortion).

![Mean motor torque, line RMS current and true power factor versus shaft speed](../plots/induction_scr_curves.png)

At 3,000 rpm, changing the firing angle from 0° to 60° cuts mean torque
from 1.26 to 1.00 Nm and RMS line current from 10.0 to 9.0 A. The 30° trace
largely overlaps 0°: a modest gate delay can make no difference if the
next gate is already enabled when the old current reaches zero.

## What changes in the cut?

First let the unloaded shaft run under full conduction. At time zero, apply
the chosen firing delay and the same load law to each run. The brake produces
two raised-cosine pulses per revolution, each 5 Nm at the peak and active
for one quarter of a tooth pitch. The pulses are indexed by shaft angle, so
slowing the shaft also slows the tooth strikes. Near running speed they
occur around 110–120 times per second, close to the motor's twice-line-
frequency torque ripple. The figure reports RMS current over each mains
cycle, not the envelope of the instantaneous peaks.

![Shaft speed and cycle RMS line current for the same cut at different firing angles](../plots/induction_scr_cut.png)

At 0° and 30°, inertia carries the shaft through the cuts and speed stays
near 3,350 rpm. At 60°, the shaft loses speed instead of recovering it and
is nearly stalled by 3 s. Over the last half-second, the stalled 60° run
draws about 13.3 A RMS, versus 6.4 A for the running 0° case. Delaying
firing even further reduces the stall current in this model (the 90° and
120° runs also stall). A smaller current at a *held speed* therefore does
not imply a smaller current in a cut.

## Model handoff

`SimmySinglePhaseScrStep` in `src/simmy_induction_single_phase.c` reuses
the single-phase rotor equations. While neither SCR conducts, both stator
currents are zero. The main winding can still develop an induced voltage:
its flux linkage is `M_main*psi_rotor_main/Lr`, so the derivative sets the
floating winding voltage. The next SCR sees the difference between this
voltage and the mains. At turn-off the integrator locates the main-current
zero, retains rotor flux, and integrates the rest of the step with the new
switch state. It does not substitute zero volts for an open winding.

The driver takes a sampled gate and voltage; the example integrates at
28.8 kHz. `tests/test_induction_scr.c` checks latching and commutation,
convergence, agreement with direct mains at full conduction, and the
loaded case where later firing increases current. The switches, source
and magnetic circuit are idealized: no holding-current threshold, snubber,
source impedance, saturation, thermal protection, or cutting mechanics
beyond the angle-indexed brake. These values are not controller ratings.
