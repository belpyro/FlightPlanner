# Flight Planner for KSP 1.12.5

Open Flight Planner using the graph button on the VAB application launcher.
The launch position comes from the selected launch site or current space center.
Ascent calculations use the parts, fuel loads and stages of the open craft.

- **Ballistics and MechJeb Simple.** Enter downrange distance, minimum apogee
  and target ground azimuth (90° by default), then click **Fit Simple profile**.
  The planner snapshots the current VAB craft and uses its own numerical model
  to fit a manual Classic / Simple profile. It searches for the lowest delta-v
  among the tested profiles, refining apogee, inclination, turn-start altitude
  and speed, turn-end altitude, final angle and turn shape. Range is the shortest
  surface arc from the launch site to the **descending 100 km crossing**,
  regardless of the game's atmosphere height. Cross-track error relative to
  the point defined by range and azimuth is also checked. The tolerance is
  max(1 km, 0.1% of range) and is shown in the window. The MechJeb Simple tab
  provides English field names, explanations, settings copying and a plot of
  the validated profile. Ideal Ballistics shows an impulsive lower bound.
- **Orbit insertion.** Enter periapsis, apoapsis and inclination. If LAN is
  specified, the window calculates the time until the launch site next crosses
  the orbital plane. Results include final orbital elements, required and
  available delta-v in vacuum-equivalent terms, and a stage breakdown. If the
  fitted profile needs more fuel than a stage contains, the deficit is shown.
- **Quick speed estimate.** On the Orbit Insertion tab, body-centered speed
  updates when you enter altitudes. Circular orbits show one value; elliptical
  orbits show speeds at both apsides. The minimum occurs at apoapsis. Launch
  delta-v is calculated separately with **Calculate trajectory**.
- **Stage sizing.** Enter payload mass, orbit altitudes, inclination and delta-v
  reserve. Each layout shows up to three engine-composition variants, ordered
  by launch mass. The mass button switches variants. A stage row opens its
  engine configuration, purchase status, burn duration and TestFlight rating,
  TWR, Isp and masses.
- **Resonance.** In Satellite Phasing, enter the target circular-orbit altitude
  and the ratio of deployment-orbit period to circular-orbit period. For three
  satellites, **4:3** gives three positions separated by **120°**. The window
  shows Pe, Ap, full-cycle duration and each satellite's circularization impulse
  at the common apsis. In Body Rotation, **1:1** gives the synchronous circular
  altitude. Remaining above one longitude also requires a prograde equatorial
  orbit. **Set as insertion target** transfers Pe and Ap while preserving the
  selected inclination and LAN.

In Payload, click **Select in VAB**, then click a craft part. Highlighted parts
are included with their current resource loads. Their mass comes from the VAB
calculation; width and height are filled automatically from model bounds.
Boundaries follow decoupler connections. If the payload spans several such
sections, disable **Boundaries at decouplers**. **Exclude branch** removes a
selected part and everything beyond it relative to the selection point.
**Manual** restores manual fields.

Sizing uses unlocked part and RealFuels configuration technologies. Purchase
status affects the UI label. The catalog includes rocket modes with sufficient
calculation data, including solid motors with known propellant mass. Only the
rocket mode of a combined engine is included. When both TestFlight limits are
available, the smaller of rated total and rated continuous burn duration is used.
An engine without a rating is marked as having no data.

In Orbit Insertion, **Use PSQP consumption for sizing** passes the open craft's
consumption as an additional initial search estimate. The reserve field specifies
the required delta-v remaining after insertion. Previous variants stay visible
when the VAB craft changes; **Compare variants** reruns sizing. Imported PSQP
consumption is retained for the same craft while the orbit, guidance settings
and launch site match. If parts changed after the PSQP calculation, the initial
estimate is marked accordingly.

Sizing builds variants from stage vacuum delta-v and checks their trajectories
with MechJeb PSQP before sorting. The initial estimate starts the search;
subsequent passes refine it from fuel remaining in solved profiles. The solver
receives each layout's actual masses, thrust, atmospheric/vacuum Isp and throttle
limits. Rows show delta-v consumed along the solved profile. Each layout also
shows vacuum delta-v, PSQP consumption and the last stage's remaining delta-v
after insertion. Layouts that reach the orbit with the requested reserve and
stay within burn-duration limits are listed first.

TWR is evaluated at the start of the corresponding phase. Engine gimbal limits
are used to estimate available lateral thrust. PSQP calculates the net thrust
direction, so the gimbal estimate does not replace torque-based control modeling.
**Check against VAB craft** runs MechJeb's stock fuel-flow simulation and checks
the same target orbit. The right panel shows vacuum delta-v and before/after-burn
masses for the actual stages, together with PSQP consumption. Variants show their
vacuum delta-v difference from the actual craft. A warning marks insufficient
reserve in the PSQP profile.

The model searches delta-v allocations at steps of up to **100 m/s** and one to
four identical engines per stage. Dry mass includes engines, tanks and the
user-specified mass of other parts per stage. For liquid stages, it accounts for
cylindrical Procedural Parts and already configured VAB tanks, including ROTanks.
VAB tanks use actual dimensions, dry mass, tank type and each RealFuels
compartment's capacity. Partial filling preserves the part's dry mass and size.
New cylinders use RealFuels tank types and coefficients. For an engine of the
same model and configuration, sizing uses the installed instance's dry mass and
parameters when that engine is present in the VAB.

Required volume is derived from propellant densities and mixture ratios. Dry
mass accounts for shell volume, propellant compartments and stock insulation.
Each lower stage carries the full wet mass of the upper stages. Liftoff thrust
is checked at the surface; upper stages are evaluated in vacuum. Solid motors
use a full propellant charge, and burn duration accounts for the thrust curve
as the charge burns. Layouts are starting points for manual craft assembly and
trajectory validation in MechJeb PSG.

Sizing respects allowed tank dimensions. Layouts outside the active RP-1 launch
complex's limits remain listed with a **!** marker. The selected variant shows
calculated values and exceeded limits for launch mass, width, height and limited
propellant supplies. Enter payload dimensions and other dry-part mass for a more
complete comparison. Among layouts with equivalent PSQP results, those within
the width limit take priority, followed by lighter variants. Height, mass and
propellant limits appear as warnings. Equal-mass variants account for existing
RP-1 tooling. Open-craft and selected-payload masses and dimensions use the same
KSP functions as the VAB. For installed RealFuels tanks, **Open craft tanks**
shows a calculation from actual RealFuels parameters beside the part's VAB dry
mass.

In Orbit Insertion, **Stages and MechJeb settings** lets you limit the final stage,
mark stages as fixed-duration or unguided, and add a coast before a stage.
Stage numbers come from **MechJeb delta-v Stats**. Stage delta-v reserves belong
to their own flight phases. Residual fuel in a discarded stage does not transfer
to an upper stage.

The Simple profile is calculated in `SimpleAscent`, `SimpleRocket` and
`SimpleOptimizer` using RK4 in an inertial frame. It accounts for gravity μ/r²,
body and atmosphere rotation, propellant consumption, decreasing mass, engine
activation and stage separation. Current dry mass comes from KSP with module
adjustments, including RealFuels. Locked resources contribute mass but do not
feed engines. Feed connectivity uses stock crossfeed sets; consumption handles
shared tanks for parallel engines and resource priorities. Engines use their
active configurations, thrust limiter, atmospheric Isp curve and remaining-fuel
thrust curve. Known TestFlight continuous-burn limits are checked per engine.
Engines that cannot be shut down continue burning after a cutoff command.

The Simple model assumes exact tracking of the manual turn profile, Corrective
steering and Limit AoA disabled, Autostage enabled and zero staging delays. Drag
uses the entered CdA and KSP atmosphere density. CdA = 0 gives zero drag.
Rotational dynamics, FAR, ullage, failure probability and engine spool-up delays
require in-game checks. Before confirmation, the profile is recalculated using
the rounded clipboard values and a smaller integration step. **Step convergence**
shows the distance between the resulting entry points. The closest profile found
is also displayed when the target is missed, with an appropriate status. Craft
or launch-site changes mark previous results as stale.

The orbital calculation uses `SimVesselManager`, `FuelFlowSimulation`,
`LogicalPlan` and the `Ascent` solver from the installed MechJeb 2.16 libraries.
The stage plan is built through that library's `PlanEditor`. The ascent model
supports simplified PSG drag with manually entered area and Cd = 0.5; zero area
disables drag. Ideal ballistics runs in `Ballistics.cs` using standard .NET math
and ends at the descending 100 km crossing. FAR, actual ascent control, engine
ignition and TestFlight reliability require a separate in-game run.

## Building and validation

```sh
python3 build.py --ksp-root /path/to/KSP --check-argo
```

The build uses Python 3, Mono with `mcs`, the installed KSP API and MechJeb
libraries. Install `dist/GameData/FlightPlanner` into `GameData`, then restart KSP.

The build checks 7,500 km Simple profiles against saved Argo-1-1M and Veles
snapshots, shared-tank consumption, discarded dry mass, energy conservation,
calculation cancellation and the descending 100 km crossing. Ideal ballistics
is checked separately by independently integrating Newtonian acceleration and
comparing against the analytical minimum delta-v on a nonrotating planet.
Other checks cover resonances, orbital speeds, stage sizing against a test
Realism Overhaul catalog and payload selection using the topology and masses of
a Veles VAB snapshot.

The `--check-argo` flag also runs both scenarios against a saved Argo-1-1M VAB
snapshot with 19 parts, LR43/LR89, XLR11 and 74.99 units of SoundingPayload. It
uses the same MechJeb libraries and runs outside Unity on saved snapshot data.
It also compares consumption for individual Veles stages using identical inputs
to both calculations.

## Release packages and CKAN metadata

`release.json` defines version 1.9.0, KSP 1.12.5 compatibility, dependencies
and the exact list of packaged files. A successful build automatically runs
`scripts/package.py`. Its outputs are:

- `dist/FlightPlanner-1.9.0.zip`
- `dist/FlightPlanner-1.9.0.zip.sha256`
- `dist/FlightPlanner-1.9.0.ckan`
- `dist/FlightPlanner.version`

CKAN installs only `GameData/FlightPlanner` from the ZIP. It contains this mod's DLLs,
resources, version file, README and MIT license. Game and third-party mod
libraries, working settings, saves and backups are excluded.
`NetKAN/FlightPlanner.netkan` is prepared for GitHub Releases; its presence alone
does not add the mod to the public CKAN catalog. Metadata URLs use the
`v1.9.0` release tag and are available once that release is published.

After changing `release.json`, synchronize source metadata before building:

```sh
python3 scripts/package.py --sync-metadata
```

The required dependency is **MechJeb2-dev 2.16.0.0-2128**. In CKAN settings,
add the optional `MechJeb2-dev` repository:
`https://ksp.sarbian.com/ckan/MechJeb2-ci.tar.gz`. The stable MechJeb version
is not supported. RealFuels and RP-1 remain optional integrations.
[MechJeb installation instructions](https://github.com/MuMech/MechJeb2#via-ckan).

## CI/CD

`.github/workflows/ci.yml` runs on pushes, pull requests and manual workflow
runs. It uses GitHub-hosted Ubuntu 24.04, Python 3.12 and Mono/.NET Framework
4.8 references. Official Actions are pinned to verified commit SHAs. Public KSP
API archives, mod dependencies and CKAN schemas are pinned by SHA-256 in `ci.json`.
No private game DLLs or personal access token are required for the build.

To run the same pipeline locally, install Mono (`mcs`, `mono`, `monodis`) and run:

```sh
python3 -m pip install -r requirements-ci.txt
python3 scripts/ci.py check
```

The pipeline recreates `dist/`, runs checks that do not require a live game,
validates metadata and ZIP contents, and writes `dist/ci-report.json`. The report
separately lists integration checks that require real KSP/Unity. The Actions
artifact contains the ZIP, SHA-256 file, `.ckan`, `.version` and report.

To release, update `release.json` and assembly versions, synchronize metadata
with `python3 scripts/package.py --sync-metadata`, commit the changes and push
a matching `vX.Y.Z` tag. The tag must exactly match the manifest version.
Publication requires a successful build triggered by a tag push to this mod's
`belpyro` repository; PRs, forks and manual checks do not publish releases.
A draft is created first, all uploaded file hashes are checked, and only then
is the release made public. Retries may repair a draft but never replace files
in an existing public release.
