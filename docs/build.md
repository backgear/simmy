# Build

```
make lib        # build/libsimmy.a
make test       # plain assert()-based test suite
make examples   # self-contained mechanical and motor experiments
make integration      # OPTIONAL -- only if a ../analog-servo sibling repo exists
make rls-integration  # OPTIONAL -- only if a ../analog-servo-rls sibling worktree exists
```

The C targets need only a C compiler and libm. Plotting examples' output
(optional, see [examples](examples.md)) needs Python, NumPy and Matplotlib.

`make integration` links the REAL `firmware/src/Control.c` from a sibling
`analog-servo` repo and replays a scenario its own native test suite
already calibrated. `make rls-integration` additionally links
`RLS.c`/`GainGlide.c` from a sibling `analog-servo-rls` worktree to
exercise its online, in-move velocity-loop self-tuner. Both are skipped
(not failed) when the sibling isn't present.

## Tests in GitHub Actions

On pull requests and pushes to `main`, GitHub Actions runs the C tests and
builds the examples with GCC and Clang. It also runs the Python suite under
`tests/`; Python tests that need external controller sources skip when those
sources are absent. The separate `characterization_fitter` suite is not part
of this workflow.

To run the same checks locally, use a Python virtual environment and run:

```sh
make -j"$(nproc)" test examples
python3 -m pip install -r tests/requirements.txt
make test-python
```

`make test-tools` runs a smaller subset that needs only the Python standard
library.

## JSON config files

Hand-rolled parser (`src/simmy_json.c`), scoped to exactly this shape --
not a general-purpose, hardened JSON parser.

```jsonc
{
  "bodies": [
    {"inertia": 64, "friction": 0.02, "stictionLimit": 0, "coulombLevel": 0,
     "gravityBias": 0, "rippleAmplitude": 60, "ripplePeriodCounts": 20,
     "frictionBumpCenter": 0, "frictionBumpHalfWidth": 0, "frictionBumpExtra": 0,
     "coulombPerForce": 0},
    {"inertia": 8, "friction": 0.01, "stictionLimit": 80, "coulombLevel": 50}
  ],
  "couplings": [
    {"springK": 3.16, "springD": 1.0, "backlashGap": 0.5, "forceLimit": 0}
  ],
  "feedbackBody": 0,
  "subSteps": 20,
  "analogChain": [
    {"type": "lag", "param0": 0.6}
  ]
}
```

`bodies` must be non-empty; `inertia` is required (no sane default --
there's no "how heavy is this body" default). Everything else defaults
to 0/disabled if omitted. `couplings` needs exactly `bodies.length - 1`
entries (extra ones are ignored, missing ones default to a no-op
coupling). `analogChain` stage `type` is one of
`gain`/`saturate`/`quantize`/`lag`/`noise`/`delay`/`slew`, using
`param0`/`param1` per stage (`delay` must be within
`[0, SIMMY_MAX_DELAY_STEPS-2]` and `slew` must be positive, or loading
fails) (see `include/simmy.h`'s enum comments for what each means).

`SimmyChainParamsFromJsonFile` and `SimmyAnalogChainParamsFromJsonFile`
each read their own top-level section from the SAME file -- one JSON
file describes a complete scenario.

### Motor sections

Each motor's physical parameters load the same way, through their own
top-level key in the same file -- so one JSON file can carry the
mechanics above and a motor section together. Everything not shown
defaults to 0/disabled, just like the mechanical sections; fields with
no sane default (the ones each motor's own physics requires to be
positive) are called out on each [motor page](motors/dc.md). In rough
order of complexity:

```jsonc
{
  "dcMotor": {
    "resistance": 0.6, "inductance": 0.002, "backEmfConstant": 0.08
  }
}
```

`SimmyDcParamsFromJsonFile` reads `dcMotor`, then runs the result through
`SimmyDcParamsValid` -- `inductance` is required (must be positive).

```jsonc
{
  "bldcMotor": {
    "polePairs": 4, "connection": "wye", "waveform": "trapezoid",
    "resistance": [0.6, 0.6, 0.6], "inductance": [0.002, 0.002, 0.002],
    "backEmfConstant": [0.08, 0.08, 0.08]
  },
  "bldcBridge": {
    "busVoltage": 24, "diodeDrop": 0.6,
    "onResistance": [0.04, 0.04, 0.04, 0.04, 0.04, 0.04]
  }
}
```

`SimmyBldcParamsFromJsonFile` reads `bldcMotor` (`connection` is
`"wye"`/`"delta"`, `waveform` is `"sine"`/`"trapezoid"`) and
`SimmyBridgeParamsFromJsonFile` reads `bldcBridge`, each validated the
same way. `inductance` is required per winding; `busVoltage` is required.
Fault-injection fields (`openWinding`, `openSwitch`) aren't part of this
schema -- they're how the fault examples perturb an otherwise healthy
motor at runtime, not a sample-motor parameter, so they stay at their
zero/disabled default.

```jsonc
{
  "pmMotor": {
    "polePairs": 4, "waveform": "trapezoid", "resistance": 0.6,
    "inductance": 0.002, "backEmfConstant": 0.08
  }
}
```

`SimmyPmParamsFromJsonFile` reads `pmMotor` for the reduced two-current
PM model (`SimmyPmStep`), as opposed to `bldcMotor`'s explicit
winding/inverter model.

```jsonc
{
  "inductionMotor": {
    "polePairs": 2, "statorResistance": 3, "rotorResistance": 2,
    "statorLeakageInductance": 0.01, "rotorLeakageInductance": 0.01,
    "magnetizingInductance": 0.18
  }
}
```

`SimmyInductionParamsFromJsonFile` reads `inductionMotor`, then runs the
result through `SimmyInductionParamsValid` -- both leakage inductances
and the magnetizing inductance are required (must be positive).

```jsonc
{
  "stepperMotor": {
    "electricalCyclesPerRev": 50, "torqueConstant": 0.4,
    "detentAmplitude": 0.012, "detentCyclesPerRev": 200
  },
  "stepperCurrentPath": {
    "gainError": [0.03, -0.03], "offset": [0.01, -0.015]
  }
}
```

`SimmyStepperParamsFromJsonFile` reads `stepperMotor`;
`SimmyStepperCurrentParamsFromJsonFile` reads `stepperCurrentPath`.
`electricalCyclesPerRev` is required; `detentCyclesPerRev` is required
only once `detentAmplitude` is nonzero.

```jsonc
{
  "reluctanceMotor": {
    "resistance": 2.0, "minInductance": 0.0005, "maxInductance": 0.05,
    "shapeMeters": 0.0005, "saturationSharpness": 2.0, "minGapMeters": 0.0002
  },
  "voiceCoilMotor": {
    "resistance": 3.0, "inductance": 0.0006, "forceConstant": 1.2
  }
}
```

`SimmyReluctanceParamsFromJsonFile` reads `reluctanceMotor`, then runs the
result through `SimmyReluctanceParamsValid` -- `minInductance`,
`maxInductance` (`> minInductance`), `shapeMeters`, `saturationSharpness`,
and `minGapMeters` are all required (no sane default for any of them).
`SimmyVoiceCoilParamsFromJsonFile` reads `voiceCoilMotor`; `inductance` is
required. See [the solenoid/linear actuator page](motors/solenoid.md) for
what each field means physically.
