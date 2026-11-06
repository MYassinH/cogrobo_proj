from glob import glob

from setuptools import find_packages, setup

package_name = "strawberry_flower_vision"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml", "README.md"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/config", glob("config/*.yaml")),
        (f"share/{package_name}/data", glob("data/*.csv")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Rim ElTobgui",
    maintainer_email="rim.eltobgui@gmail.com",
    description="Flower detection, contact point and pose estimation for the strawberry greenhouse.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            f"flower_perception = {package_name}.nodes.flower_perception_node:main",
            f"target_selector = {package_name}.nodes.target_selector_node:main",
            f"vision_evaluator = {package_name}.nodes.vision_evaluator_node:main",
            f"dataset_recorder = {package_name}.nodes.dataset_recorder_node:main",
            f"head_sweep = {package_name}.nodes.head_sweep_node:main",
            f"dataset_replay = {package_name}.nodes.dataset_replay_node:main",
            f"gazebo_localizer = {package_name}.nodes.gazebo_localizer_node:main",
            f"generate_ground_truth = {package_name}.tools.generate_ground_truth:main",
            f"evaluate_dataset = {package_name}.tools.evaluate_dataset:main",
            f"render_scene = {package_name}.tools.render_scene:main",
            f"train_yolo = {package_name}.tools.train_yolo:main",
        ],
    },
)
