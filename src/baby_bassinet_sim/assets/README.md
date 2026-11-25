# Nursery assets

These local models use SDF, meters, kilograms and a Z-up coordinate system.
The launch file adds this directory to `GZ_SIM_RESOURCE_PATH`, and CMake installs
it with the package. No asset downloads are needed when launching the world.

| Model folder | Geometry | Behavior | Dimensions / reference |
| --- | --- | --- | --- |
| `nursery_crib` | Textured OBJ with mesh collision | Static | 1.40 × 0.80 × 1.15 m, mattress top at about 0.48 m |
| `nursery_baby` | Textured OBJ with simple collision shapes | Static | 0.55 m long, origin on mattress |
| `nursery_blanket` | Folded blanket mesh with thin box collision | Static rigid prop | 0.42 × 0.62 m; origin on mattress |
| `toy_ball` | Beach ball mesh with sphere collision | Dynamic, 0.10 kg | Radius 0.07 m; origin at center |
| `toy_block` | Alphabet block mesh with box collision | Dynamic, 0.08 kg | 0.08 m cube; origin at center |
| `toy_teddy` | Bear mesh with compound collision | Dynamic, 0.20 kg | About 0.30 m tall; origin at feet |
| `nursery_basket` | Open toy bin mesh | Static | 0.48 × 0.36 × 0.30 m |
| `nursery_chair` | Lounge chair mesh | Static | 0.50 m wide and 0.77 m tall |
| `obstacle_box` | Cardboard box mesh with box collision | Dynamic, 1.50 kg | 0.35 × 0.30 × 0.30 m; origin at center |
| `nursery_room` | Tiled wall meshes and SDF bedroom props | Static | 8 × 8 m interior area; walls 2.50 m tall |

The baby and crib use Sketchfab models. The blanket, toys, furniture, and
wall meshes come from Poly Pizza. The floor, rug, bed, and window use
original SDF shapes. See [ASSETS.md](../../../ASSETS.md) for creator credits,
licenses, and triangle counts. The meshes and
materials are checked in so the scene runs without downloading models.

The imported baby uses a static pose, the blanket is a rigid prop and the crib
is fixed. Simple collision shapes give the rolling and pickup props predictable
physics. The original Gazebo entity names stay the same for ROS integrations.

## Scene layout

The default scene leaves the baby's face visible and places the blanket at the
foot of the mattress. The crib is centered at `(2, 0)`. The teddy bear and
second block sit on the mattress. The ball and the block at `(1.15, -0.72)`
are on the floor near the robot's approach from `(0, 0)`. The room is open
on the negative Y side. The floor and rug are visuals over the existing
ground collision. The bed uses box collisions against the back wall.

Both worlds are named `empty` so the TurtleBot launch can use the same world
name. The covered scene moves the blanket over the baby's face. Apply layout
changes to both world files to keep the setups comparable.

The [main README](../../../README.md#choose-a-gazebo-test-scene) has launch
commands. The [testing guide](../../../docs/TESTING.md) explains how to check
the layout, assets, and sensors.

Resource layout follows the official [Gazebo resource lookup documentation](https://gazebosim.org/api/sim/8/resources.html)
and [Harmonic SDF world guide](https://gazebosim.org/docs/harmonic/sdf_worlds/).
