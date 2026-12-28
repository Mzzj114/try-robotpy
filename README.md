# try-robotpy

Team 8326's RobotPy 2026 testbed for the 2027 FRC season. It runs an MK4i swerve drivetrain, a two-stage arm with a grabber, three Limelight MegaTag2 cameras, and PathPlanner autos on a roboRIO 2.0.

## Running it

Requires Python 3.14 and the project virtual environment.

```powershell
.venv\Scripts\activate
python -m robotpy sim          # GUI simulation
python -m robotpy sim --nogui  # headless simulation
python -m robotpy test         # unit and sim tests
python -m robotpy deploy       # deploy to roboRIO
python -m robotpy deploy --skip-tests --no-install # fast deploy
```

## Docs

- `AGENTS.md` covers architecture, controls, dashboard tuning, and vendor API gotchas.
- `docs/` holds arm control math, custom Limelight `.fmap` maps, and drive SysId numbers.
