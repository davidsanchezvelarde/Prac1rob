"""Comprueba el estilo PEP-8 del paquete con la configuracion estandar de ament."""

from ament_flake8.main import main_with_errors
import pytest


@pytest.mark.flake8
@pytest.mark.linter
def test_flake8() -> None:
    """Falla si flake8 encuentra algun incumplimiento de estilo."""
    codigo_retorno, errores = main_with_errors(argv=[])
    assert codigo_retorno == 0, f'Se encontraron {len(errores)} errores de estilo:\n' + \
        '\n'.join(errores)
