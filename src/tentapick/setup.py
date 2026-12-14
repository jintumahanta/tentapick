from glob import glob
from setuptools import setup

package_name = "tentapick"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml") + glob("config/*.config")),
        ("share/" + package_name + "/worlds", glob("worlds/*.sdf")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Jintumoni Mahanta",
    maintainer_email="jintumahanta8@gmail.com",
    description="TentaPick test lab: perception, planning, pick-and-place, gestures, trials",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "brain = tentapick.brain_node:main",
            "trial_runner = tentapick.trial_runner:main",
            "gen_world = tentapick.worldgen:main",
            "offline_trials = tentapick.offline_trials:main",
            "check_sim = tentapick.check_sim:main",
            "lab = tentapick.lab_node:main",
            "cmd = tentapick.cmd_tool:main",
        ],
    },
)
