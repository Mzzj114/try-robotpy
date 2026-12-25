# Home-locked trajectory measurements · 2026-12-25

**Both identifications are inconclusive. Hardware remains blocked.** Neither
fixture supplied the two 15°/s training directions. No gains were fitted or
recommended. These are simulations of the arm without a grabber.

## Reproduce

From the isolated robot checkout, with `try-sysid` at `e1ced4e`:

```powershell
$env:CPU = $env:PYTHON_CPU_COUNT = '4'
. D:\Program\Hardware\try-robotpy\.venv\Scripts\Activate.ps1
$analysis = 'D:\Program\Hardware\try-sysid\.venv\Scripts\python.exe'
& $analysis -m pytest -q tools/test_arm_report.py
foreach ($kp in '1','0.8') {
    $env:ARM_CAPTURE_SESSION = [guid]::NewGuid().ToString()
    $folder = Join-Path $PWD "logs\arm-$env:ARM_CAPTURE_SESSION"
    $env:ARM_CAPTURE_DIR = $folder
    $env:ARM_CAPTURE_KP = $kp
    $env:ARM_EXPERIMENT_SIM = '1'
    try {
        python -m robotpy test -j 1 -- -k test_capture_fixture
        if ($LASTEXITCODE) { throw "Capture failed: $folder" }
    } finally {
        Remove-Item Env:ARM_CAPTURE_DIR, Env:ARM_EXPERIMENT_SIM, Env:ARM_CAPTURE_KP, Env:ARM_CAPTURE_SESSION
    }
    & $analysis tools/arm_report.py $folder
    if ($LASTEXITCODE) { throw "Check evidence: $folder" }
}
python -m robotpy test
```

`-j 1` serializes the isolated workers, elbow before shoulder. Leave the
folder absent: the elbow worker creates it exclusively and writes `session.json`.
Each worker reserves its fixture with a `.claim` file. Both manifests must
match the session UUID and feedback gain before either fit can run. A passed
preflight requires outbound evidence; missing data fails verification. Each press
uses local controls, one 20 ms step at a time. No deployment or live
NetworkTables connection is needed. Local ignored evidence:

- Nominal: `logs/arm-76475ed9-3eff-47e6-b9d2-9e30e59c3b73/`
- Separate feedback trial: `logs/arm-5d662882-b8ed-4f0f-a52c-8c8e9ed892b0/`

Each contains `elbow.wpilog`, `shoulder.wpilog`, matching `.manifest.json`
and `.toml` files, and `report.json`. The manifests contain qualification
trials, limits, truth, sample times, extrema, margins, leg IDs, SHA-256 and
return links. The analyzer inventory matched both sets. All four TOMLs
are deliberately non-runnable (`runs = []`); `resolve` rejects each.

## Motion and stopping

Arming, re-arming and every outbound or return press require both measured
speeds ≤0.05°/s in magnitude. Each leg starts from a zero-speed reference.
At the former 0.25°/s limit the locked elbow's 2.27 ms time constant implies
about 110°/s² of initial deceleration, before the next peak check. At home
the worst measured peak was 110.52°/s². `test_start_velocity_first_output`
checks both signs of residual motion against both 5°/s travel directions
with the qualified caps and nominal feedback. Holding the first output for
20 ms at the new boundary gave substep peaks up to 22.32°/s² elbow and
4.03°/s² shoulder (rounded). Repeating both captures with this gate left
the recorded extrema and progression unchanged.

Both feedback settings independently screened 16 elbow and 8 shoulder
trials, including release in both directions. The first caps to pass were
2.5 and 10°/s² respectively. Higher caps tripped the 32°/s² preflight
threshold, which reserves 4°/s² below the hard ceiling. Some rejected
preflight simulations exceeded 36°/s² (e.g. 45.35°/s² elbow at the 20 cap).
The following extrema cover the qualified recordings, including deliberate
returns. Position comes from encoders; speed and acceleration include
physics substeps. Margin is remaining directional travel after reserving
the shaped stop with 40 ms delay, worst-case acceleration and 1° uncertainty.

| Joint, kp (V/rad) | Samples | Angle (°) | Peak °/s | Peak °/s² | Min margin ° | Max tracking error ° | Max applied V |
|---|---:|---:|---:|---:|---:|---:|---:|
| Elbow 1 | 2947 | 149.987–210.013 | 6.924 | 24.475 | 4.155 | 0.0223 | 0.14741 |
| Shoulder 1 | 2433 | 69.940–110.060 | 11.367 | 18.016 | 3.794 | 0.0683 | 0.27626 |
| Elbow 0.8 | 2947 | 149.984–210.016 | 6.925 | 24.471 | 4.150 | 0.0262 | 0.14742 |
| Shoulder 0.8 | 2432 | 69.934–110.066 | 11.369 | 18.007 | 3.793 | 0.0729 | 0.27631 |

Per session, elbow had 3 outbound markers and 3 home legs; shoulder had
5 and 5. At nominal feedback the elbow passed 5°/s both ways (5.014 each).
Shoulder passed 5 (5.051 both ways) and 10 (10.073 both ways). Each of
these six sweeps had a valid linked return. The next forward sweeps peaked
at 6.923 of 10 and 11.352 of 15°/s. The ramps filled the available travel
before reaching the 90% minimum for 100 ms. Both ended `untested`; separate
home presses reached `ready` without progression credit. No higher speed or
opposite direction was attempted after failure. At kp 0.8 the same gates
failed at 6.923 and 11.349°/s. No accepted peak exceeded 110% of target.

The 20°/s and 36°/s² bounds held during recording. Passive voltage was zero;
maximum apparent drift was below 0.000006° (reject at 2°). The 2° tracking
trip leaves room for encoder and following error while remaining below
the smallest observed stopping margin. Armed sample age was 5 ms; the
40 ms freshness limit matches the delay budget. The initial disarmed row
precedes the first sensor update and is excluded. The 1 V request trip is
over three times the largest demand but well below the simulated rail.
Settling and hold through button release took at most 0.78 s versus a 2 s
allowance. Rest requires ≤0.5° and ≤0.25°/s, with 0.25 s settling and 0.5 s
hold. The 0.5°/s opposing-motion trip allows small settling corrections;
stall requires <0.25°/s for 0.5 s while requesting >2°/s.

The final disabled rows show suppressed output. `test_measured_release`
checks rise, cruise and fall for both signs on each plant through stopped
hold. In those 12 trials the reference never reversed. Measured settling
corrections briefly reversed by up to 0.012°/s elbow and 0.039°/s shoulder,
below the opposing-motion trip. `test_peak_and_limited_input` detects a substep spike hidden by a
control interval and suppresses output after injected clipping.
`test_no_restart` and `test_rejected_button_blocks_rearm` exercise held
buttons across disable. The simulator freezes when disabled; unpowered
motion and mechanical arrest remain unverified.

## Identification and sensitivity

At nominal 5°/s the forward/reverse mean hold voltages were +42.63/−42.63 mV
elbow and −126.86/+126.86 mV shoulder. These are gravity diagnostics only.
The constrained plant truth in SI units is kS = 0 V, kV = 1.024786 V·s/rad,
kA = 0.002324/0.018391 V·s²/rad and effective kG = 0.085490/0.369018 V
(elbow/shoulder). Folded shoulder gravity is **kG1 − kG2**. This pose
cannot separate the terms. At 20 ms sampling, the 2.27 and 17.95 ms time
constants also raise a transient-resolution concern.

For accepted sweeps, subtract the truth-model voltage using centered
velocity differences from the applied voltage at the sample, then repeat
with the previous sample's voltage. Values below are forward/reverse in mV.
The delay changes residual sign and reduces RMS, especially on the elbow.
The derivative spans adjacent held inputs, so this comparison alone cannot
establish a sensor delay. Feedback sensitivity was small at these speeds.

| Joint °/s | Nominal mean | Nominal RMS | 20 ms delayed RMS | kp 0.8 RMS |
|---|---:|---:|---:|---:|
| Elbow 5 | +0.083/−0.083 | 0.480/0.480 | 0.061/0.061 | 0.480/0.480 |
| Shoulder 5 | −0.313/+0.313 | 0.920/0.919 | 0.664/0.664 | 0.919/0.920 |
| Shoulder 10 | −0.421/+0.421 | 1.486/1.486 | 1.077/1.077 | 1.486/1.486 |

Training requires only the four 5 and 15°/s sweeps, reserving both 10°/s
directions for independent replay. Neither session qualified. Fit errors,
conditioning, `missing_tests` diagnostics, fixed-gain replay and changes in
fitted coefficients with delay or feedback are unavailable. Synthetic
analyzer tests exercise both channel mappings, missing dynamic tests,
unresolved transient rejection, truth limits (5% kV, 10% kA and gravity,
0.05 V kS), and separate directional RMSE/RMS ≤20% after the initial sample.
They contribute no experimental gains.

## Hardware prerequisites

Require separate approval, measured geometry and CAD swept-volume checks
against both modules, verified fixture strength and deflection, independent
mechanical protection, physical homing and encoder signs, measured stopping
behavior including power loss, electrical/current limits and signed applied
voltage verification, sufficient sensor bandwidth for acceleration peaks,
and removal or isolation of the remote debug console. These simulations
establish neither physical clearance nor hardware safety.
