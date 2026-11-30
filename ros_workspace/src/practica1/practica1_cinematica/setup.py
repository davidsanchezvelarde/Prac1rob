"""Instalacion del paquete practica1_cinematica."""

from glob import glob
import os

from setuptools import find_packages, setup

NOMBRE_PAQUETE = 'practica1_cinematica'

setup(
    name=NOMBRE_PAQUETE,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + NOMBRE_PAQUETE]),
        ('share/' + NOMBRE_PAQUETE, ['package.xml']),
        (os.path.join('share', NOMBRE_PAQUETE, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='David Sanchez Velarde, Gorka Ruiz',
    maintainer_email='contacto.sanchezvelardedavid@gmail.com',
    description='Registro de la cinematica articular del UR3e durante trayectorias '
                'Joint, Lineal y Circular.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'registrador_cinematica = practica1_cinematica.registrador_cinematica:main',
            'ejecutor_trayectorias = practica1_cinematica.ejecutor_trayectorias:main',
            'graficar_cinematica = practica1_cinematica.graficar_cinematica:main',
        ],
    },
)
