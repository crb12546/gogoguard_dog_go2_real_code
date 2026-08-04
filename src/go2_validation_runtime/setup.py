from glob import glob
from setuptools import setup


package_name = "go2_validation_runtime"


setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="GoGoGuard",
    maintainer_email="devnull@example.com",
    description="External-reference validation trace recorder",
    license="Proprietary",
    entry_points={
        "console_scripts": [
            "validation_trace_recorder = go2_validation_runtime.validation_trace_recorder:main",
            "validation_safety_adapter = go2_validation_runtime.validation_safety_adapter:main",
            "validate_validation_suite = go2_validation_runtime.suite_plan:main",
            "validation_suite_runner = go2_validation_runtime.validation_suite_runner:main",
            "static_runtime_commissioning = go2_validation_runtime.static_runtime_commissioning:main",
            "candidate_static_smoke = go2_validation_runtime.candidate_static_smoke:main",
            "evaluate_fast_start = go2_validation_runtime.fast_start_commissioning:main",
        ],
    },
)
