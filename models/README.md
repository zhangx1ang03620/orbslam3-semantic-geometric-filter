# Models

No weights are stored here. Instance masks come from pretrained COCO models of Ultralytics
(`yolo26m-seg.pt`, `yolo26n-seg.pt`), downloaded automatically by `ultralytics==8.4.224`.
No model was trained or fine-tuned in this project. Ultralytics is licensed under AGPL-3.0.

Generation parameters: confidence 0.25, image size 640, at most 100 detections,
classes person, bicycle, car, motorcycle, bus, truck, chair
(`scripts/masks/gen_masks_car.py`, `notebooks/colab_car_masks.ipynb`).
