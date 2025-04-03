#!/usr/bin/env bash

source $HOME/TurtleBot/setup.bash

# create a list of models to test
models=(
    "model_v1s_ncnn_model"
    "model_v2s_ncnn_model"
    "model_v3s_ncnn_model"
    "model_v4s_ncnn_model"
    "model_v1n_ncnn_model"
    "model_v2n_ncnn_model"
    "model_v3n_ncnn_model"
    "model_v4n_ncnn_model"
)

# loop through the models and run the yolo11_detector node for each one
for model in "${models[@]}"; do
    export YOLO_MODEL="$model"
    ros2 run yolo11_detector yolo11_detector
done
