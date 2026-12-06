# Drone tilt simulation: effect of a payload on the centre of gravity

A simple physics simulation of how a drone tilts when a sensor payload is attached off-centre, and how a PID controller brings it back to level.

Made for the Simulation Model assignment of the **Master Next Level Engineering (MNLE)**, HU University of Applied Sciences Utrecht, as part of the **SHM Next** drone project (attaching a ~0.5 kg structural health monitoring sensor node to a drone).

![Tilt angle for different payload masses](images/tilt_vs_payload_mass.png)

## What it does

- Models the drone as a rigid body that rotates around one axis (roll).
- A payload of mass `m` at distance `d` from the axis creates a gravity torque `M = m·g·d` and increases the moment of inertia `I = I_drone + m·d²`.
- A PID controller produces a counter-torque from the tilt angle, its integral and the angular speed.
- The motion is integrated step by step with the Euler method (time step 0.01 s, 10 s).
- Output: an animation of the tilting drone and a plot comparing four payload masses against a 5° tilt limit.

## Results (d = 0.15 m)

| Payload mass | Max tilt | Tilt after 10 s | Within 5° limit? |
|---|---|---|---|
| 0.1 kg | 1.33° | 0.53° | Yes |
| 0.3 kg | 3.98° | 1.58° | Yes |
| 0.5 kg | 6.65° | 2.64° | No (peak) |
| 0.8 kg | 10.67° | 4.22° | No |

With the current controller gains, a 0.5 kg node at 15 cm stays above the 5° limit for about the first 4 seconds. Mounting it closer to the centre or tuning the controller would reduce the peak.

## How to run

**Google Colab (easiest):** upload `drone_cog_simulation.py` into a code cell and run it. The animation shows inside the notebook.

**Locally:**

```bash
pip install -r requirements.txt
python drone_cog_simulation.py
```

## Parameters you can change

At the top of the file: `PAYLOAD_MASS`, `PAYLOAD_DISTANCE`, the PID gains `KP`, `KI`, `KD`, `DT` and `SIM_TIME`.

## Limitations

- One axis only (2D), no thrust dynamics, wind or motor limits.
- Euler integration: a smaller time step gives more accurate results.

## Credits

The structure (animation and plotting) is based on the lecturer's class example. The simulation core (`simulate()`) is my own work.
