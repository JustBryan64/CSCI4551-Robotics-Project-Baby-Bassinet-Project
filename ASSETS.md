# Nursery asset sources

| Asset | Source and creator | License |
| --- | --- | --- |
| Baby | [Baby](https://sketchfab.com/3d-models/baby-452ee1d9783e49f2a480fca806014b91), darksoundlab | [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) |
| Crib | [Baby crib](https://sketchfab.com/3d-models/baby-crib-d02ba46d170143e58ec7f9e4c7edb09c), amanduca | CC BY 4.0 |
| Blanket | [Blankets](https://poly.pizza/m/5CEwkJvkU9V), Poly by Google | [CC BY 3.0](https://creativecommons.org/licenses/by/3.0/) |
| Ball | [Beach ball](https://poly.pizza/m/4IwPTeOmq6c), the_ normalgamer | CC BY 3.0 |
| Toy block | [Toy Block](https://poly.pizza/m/RtwMoLvuTl), GreatGavino | CC BY 3.0 |
| Teddy bear | [Bear](https://poly.pizza/m/3Eb9oLfZYIc), jiang liu | CC BY 3.0 |
| Toy bin | [Box Open](https://poly.pizza/m/8pS7JRvUjp), Kenney | [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/) |
| Chair | [Lounge Chair](https://poly.pizza/m/PImRvMqW1O), Kenney | CC0 1.0 |
| Room walls | [Wall](https://poly.pizza/m/N8d0nkQGOn), Kenney | CC0 1.0 |
| Cardboard obstacle | [Cardboard Box Closed](https://poly.pizza/m/zv8NvYfT9B), Kenney | CC0 1.0 |

The models were converted to OBJ and oriented and scaled for the Gazebo scene.
The baby and crib use their original base color textures. Each model directory
contains an attribution file with details. See the
[asset guide](src/baby_bassinet_sim/assets/README.md) for simulation behavior,
dimensions, and launch commands.

## Asset log

### November 25, 2026

The three most detailed render meshes were reduced from 100,196 to 22,799
triangles combined. The lower triangle counts apply to both demo scenes.
The crib's collision mesh is still the original. The blanket uses the same
collision box and poses in the face-visible and face-covered scenes.

| Model folder | Render triangles | Change |
| --- | ---: | --- |
| [nursery_baby](src/baby_bassinet_sim/assets/nursery_baby/ATTRIBUTION.md) | 13,000 | Reduced from 52,082; original texture retained |
| [nursery_crib](src/baby_bassinet_sim/assets/nursery_crib/ATTRIBUTION.md) | 7,999 | Reduced from 28,840; original texture retained |
| [nursery_blanket](src/baby_bassinet_sim/assets/nursery_blanket/ATTRIBUTION.md) | 1,800 | Reduced from 19,274; both materials retained |
| [toy_teddy](src/baby_bassinet_sim/assets/toy_teddy/ATTRIBUTION.md) | 5,110 | Existing mesh |
| [toy_block](src/baby_bassinet_sim/assets/toy_block/ATTRIBUTION.md) | 2,328 | Existing mesh, used twice per scene |
| [nursery_chair](src/baby_bassinet_sim/assets/nursery_chair/ATTRIBUTION.md) | 376 | Existing mesh |
| [toy_ball](src/baby_bassinet_sim/assets/toy_ball/ATTRIBUTION.md) | 192 | Existing mesh |
| [nursery_basket](src/baby_bassinet_sim/assets/nursery_basket/ATTRIBUTION.md) | 156 | Existing mesh |
| [obstacle_box](src/baby_bassinet_sim/assets/obstacle_box/ATTRIBUTION.md) | 120 | Existing mesh |
| [nursery_room](src/baby_bassinet_sim/assets/nursery_room/ATTRIBUTION.md) | 10 per wall panel | Existing panels plus 18 original SDF boxes for the floor, rug, bed, and window |

The floor and rug are visual overlays on the existing drive surface. The bed
has simple box collisions and sits against the back wall. The window is
decorative. These additions use solid colors and no extra downloads.

Both scenes place the teddy bear and the second toy block on the crib
mattress. The first block remains on the floor for the robot pickup test.

## Additional candidates

These downloads are options for future scene variants and have not been imported.

| Asset | Source and creator | License and format |
| --- | --- | --- |
| Rubber duck | [Rubber Duck](https://poly.pizza/m/oH3dEdlDpB), CreativeTrio | CC0, glTF or FBX |
| Baby bottle | [Baby Bottle](https://poly.pizza/m/JfV0hnRyAt), MiniPoly | CC0, glTF or FBX |
| Alternate blanket | [Throw Blanket Folded](https://3dassets.dev/assets/bedroom-and-living-room-furniture-throw-blanket-folded-b8e51506), 3D Assets | CC0, GLB, AI-generated |

## Robot arm

- OpenMANIPULATOR-X description and bringup packages: ROBOTIS, [ROBOTIS-GIT/open_manipulator](https://github.com/ROBOTIS-GIT/open_manipulator) (`jazzy` branch), Apache License 2.0. Included as a Git submodule at `src/open_manipulator`.
- Changes made at launch time (the submodule itself is not modified): joint effort limits are lowered, the arm runs in the `/arm` namespace, and the model is uniformly scaled and mounted on the crib's foot rail (`src/baby_bassinet_sim/launch/arm.launch.py`).
