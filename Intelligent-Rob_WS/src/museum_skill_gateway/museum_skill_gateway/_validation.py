from math import isfinite


def finite_number(value: object, field: str) -> float:
    message = f'{field} must be a finite number'
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(message)
    try:
        number = float(value)
    except OverflowError as error:
        raise ValueError(message) from error
    if not isfinite(number):
        raise ValueError(message)
    return number
