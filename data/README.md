# Data

Nothing large is stored in the repository.

## TUM RGB-D (public)
Sequences `fr3/walking_xyz` and `fr3/walking_halfsphere` from <https://cvg.cit.tum.de/data/datasets/rgbd-dataset/download>.
`scripts/run/download_tum.sh` fetches the fr3 sequences with resume. Cite Sturm et al., IROS 2012.

## Robot recordings (own)
Twelve monocular recordings (640x480, about 11 fps, TUM layout: `rgb/`, `rgb.txt`, `meta.json`) and their instance masks.

| group | content | recordings |
|---|---|---|
| S1 | static scene (control) | S1_run2, S1_run3, S1_run4 |
| S2 | a person walking | S2_run1 – S2_run3 |
| S3 | a static empty chair | S3_run1 – S3_run3 |
| S4 | the chair is static, then pushed by a person | S4_run1 – S4_run3 |

**Download link:** _to be added_

Expected layout in the workspace (`$SLAM_WS`, default `~/slam_ws`):

```
car_data/<recording>/rgb.txt, rgb/*.png
car_masks/masks/yolo26m-seg/<recording>/<timestamp>.png, instances.csv, meta.json
datasets/seq/<TUM sequence>/...
masks/yolo26m-seg/<TUM sequence>/...
```

Mask format: 8-bit single channel PNG with the same file name as the image; 0 is background, 1..N are instance ids.
