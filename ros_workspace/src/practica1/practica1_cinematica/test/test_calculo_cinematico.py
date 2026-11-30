"""Pruebas de la logica numerica del registrador (no necesitan ROS en marcha)."""

import math

import numpy as np
from practica1_cinematica.calculo_cinematico import (
    Derivador,
    DetectorMovimiento,
    EstimadorCinematico,
    FiltroMediana,
    FiltroPasoBajo,
)
import pytest

PERIODO_MUESTREO_S = 0.002  # 500 Hz, como /joint_states en la simulacion
FRECUENCIA_CORTE_HZ = 10.0
TAMANO_VENTANA_MEDIANA = 5
UMBRAL_VELOCIDAD = 0.01
TIEMPO_REPOSO_S = 0.2


def test_filtro_rechaza_frecuencia_no_positiva() -> None:
    """Una frecuencia de corte nula no tiene sentido fisico."""
    with pytest.raises(ValueError):
        FiltroPasoBajo(0.0)


def test_filtro_converge_a_senal_constante() -> None:
    """Tras varias constantes de tiempo, la salida alcanza una entrada constante."""
    filtro = FiltroPasoBajo(FRECUENCIA_CORTE_HZ)
    filtro.actualizar(np.zeros(2), 0.0)
    salida = np.zeros(2)
    for _ in range(500):
        salida = filtro.actualizar(np.array([1.0, -2.0]), PERIODO_MUESTREO_S)
    np.testing.assert_allclose(salida, [1.0, -2.0], atol=1e-6)


def test_filtro_atenua_ruido_alterno() -> None:
    """Un ruido que cambia de signo en cada muestra (frecuencia de Nyquist) se atenua."""
    filtro = FiltroPasoBajo(FRECUENCIA_CORTE_HZ)
    amplitud_ruido = 0.1
    salidas = [filtro.actualizar(np.array([1.0 + amplitud_ruido * (-1) ** k]),
                                 PERIODO_MUESTREO_S)[0] for k in range(1000)]
    rizado = max(salidas[-100:]) - min(salidas[-100:])
    assert rizado < 0.2 * 2 * amplitud_ruido


@pytest.mark.parametrize('tamano', [0, 4])
def test_mediana_rechaza_ventana_no_valida(tamano: int) -> None:
    """La ventana debe ser impar y positiva."""
    with pytest.raises(ValueError):
        FiltroMediana(tamano)


def test_mediana_elimina_pico_aislado() -> None:
    """Un valor atipico de una sola muestra desaparece por completo de la salida."""
    filtro = FiltroMediana(TAMANO_VENTANA_MEDIANA)
    entrada = [0.3, 0.3, 0.3, -5.0, 0.3, 0.3, 0.3]
    salida = [filtro.actualizar(np.array([valor]))[0] for valor in entrada]
    assert salida[TAMANO_VENTANA_MEDIANA - 1:] == pytest.approx([0.3] * 3)


def test_derivador_de_rampa_es_constante() -> None:
    """La derivada de x = 3 t es 3 (salvo la primera muestra, sin historia)."""
    derivador = Derivador()
    assert derivador.actualizar(np.array([0.0]), 0.0)[0] == 0.0
    for k in range(1, 10):
        derivada = derivador.actualizar(np.array([3.0 * k * PERIODO_MUESTREO_S]),
                                        PERIODO_MUESTREO_S)
        assert derivada[0] == pytest.approx(3.0)


def test_estimador_descarta_muestras_repetidas_o_desordenadas() -> None:
    """Un instante igual o anterior al ultimo procesado no genera muestra."""
    estimador = EstimadorCinematico(FRECUENCIA_CORTE_HZ, TAMANO_VENTANA_MEDIANA)
    assert estimador.actualizar(1.0, np.zeros(1), np.zeros(1)) is not None
    assert estimador.actualizar(1.0, np.zeros(1), np.zeros(1)) is None
    assert estimador.actualizar(0.5, np.zeros(1), np.zeros(1)) is None


def test_estimador_recupera_aceleracion_de_movimiento_sinusoidal() -> None:
    """
    Con q = sin(w t) la aceleracion es -w^2 sin(w t): su amplitud debe ser w^2.

    Se compara la amplitud y no el valor instantaneo porque los filtros introducen un
    retraso de fase (unas decenas de ms) que es inherente a filtrar en tiempo real.
    """
    pulsacion = 2.0 * math.pi * 0.5  # 0.5 Hz: lento comparado con la frecuencia de corte
    estimador = EstimadorCinematico(FRECUENCIA_CORTE_HZ, TAMANO_VENTANA_MEDIANA)
    muestras_por_periodo = round(2.0 * math.pi / pulsacion / PERIODO_MUESTREO_S)
    aceleraciones: list[float] = []
    for k in range(3 * muestras_por_periodo):
        tiempo = k * PERIODO_MUESTREO_S
        muestra = estimador.actualizar(
            tiempo, np.array([math.sin(pulsacion * tiempo)]),
            np.array([pulsacion * math.cos(pulsacion * tiempo)]))
        assert muestra is not None
        aceleraciones.append(float(muestra.aceleraciones[0]))
    # Se descarta el transitorio inicial y se mide la amplitud en el ultimo periodo.
    ultimo_periodo = aceleraciones[-muestras_por_periodo:]
    assert max(ultimo_periodo) == pytest.approx(pulsacion ** 2, rel=0.05)
    assert min(ultimo_periodo) == pytest.approx(-pulsacion ** 2, rel=0.05)


def test_estimador_deriva_velocidad_si_el_mensaje_no_la_trae() -> None:
    """Sin velocidades medidas, la velocidad se obtiene derivando la posicion."""
    estimador = EstimadorCinematico(FRECUENCIA_CORTE_HZ, TAMANO_VENTANA_MEDIANA)
    velocidad_real = 0.5
    muestra = None
    for k in range(1000):
        tiempo = k * PERIODO_MUESTREO_S
        muestra = estimador.actualizar(tiempo, np.array([velocidad_real * tiempo]), None)
    assert muestra is not None
    assert muestra.velocidades[0] == pytest.approx(velocidad_real, rel=1e-3)
    assert muestra.aceleraciones[0] == pytest.approx(0.0, abs=1e-3)


def test_detector_movimiento_con_histeresis() -> None:
    """Arranca al superar el umbral y solo para tras TIEMPO_REPOSO_S por debajo."""
    detector = DetectorMovimiento(UMBRAL_VELOCIDAD, TIEMPO_REPOSO_S)
    quieto = np.zeros(6)
    moviendose = np.full(6, 10 * UMBRAL_VELOCIDAD)

    assert not detector.actualizar(0.0, quieto)
    assert detector.actualizar(1.0, moviendose)
    # Un paso instantaneo por cero (inversion de sentido) no corta el movimiento.
    assert detector.actualizar(1.0 + TIEMPO_REPOSO_S / 2, quieto)
    assert not detector.actualizar(1.0 + TIEMPO_REPOSO_S * 1.01, quieto)
