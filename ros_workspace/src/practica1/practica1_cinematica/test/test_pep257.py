"""Comprueba que los docstrings siguen la convencion PEP-257."""

from ament_pep257.main import main
import pytest


@pytest.mark.linter
@pytest.mark.pep257
def test_pep257() -> None:
    """Falla si algun docstring no cumple PEP-257."""
    assert main(argv=['.', 'test']) == 0, 'Se encontraron errores de docstrings'
