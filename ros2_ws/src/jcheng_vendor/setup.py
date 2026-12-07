from setuptools import find_packages, setup

package_name = "jcheng_vendor"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="JerichoCheng",
    maintainer_email="chengkewei77@gmail.com",
    description="Supervised vendor hardware runtime for M5.2 single-joint and gripper motion",
    license="Proprietary (license review pending)",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "jcheng_vendor_runtime = jcheng_vendor.node:main",
            "jcheng_gateway_vendor = jcheng_vendor.gateway_node:main",
            "jcheng_piper_runtime = jcheng_vendor.piper_runtime_node:main",
            "jcheng_piper_gateway = jcheng_vendor.piper_gateway_node:main",
            "jcheng_dexhand021s = jcheng_vendor.dexhand021s_node:main",
            "jcheng_dexhand021s_json = jcheng_vendor.dexhand021s_cli:main",
        ]
    },
)
