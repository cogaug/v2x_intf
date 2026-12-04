from setuptools import find_packages, setup

package_name = 'v2x_intf_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    # ASN.1 modules read at runtime. The SAE files (v2x_core/asn1) are
    # licensed and not in git: they are installed only if present at build.
    package_data={
        'v2x_core': [
            'asn1_itt/*.asn',
            'asn1/*.asn',
            'asn1/V2X ASN.1 Module Collection 2024/*.asn',
        ],
    },
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'pycrate>=0.8'],
    zip_safe=True,
    maintainer='woojin',
    maintainer_email='woojin@it-telecom.co.kr',
    description='ROS 2 UDP bridge for V2X messages',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'v2x_intf_node = v2x_intf_pkg.main:main',
            'v2x_msg_test = v2x_intf_pkg.V2XMsgTest:main',
            'v2v_msg_test = v2x_intf_pkg.V2VMsgTest:main',
        ],
    },
)
