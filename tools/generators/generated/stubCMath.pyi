def sin(x: ArrayLike) -> Union[float, NDArray]: 
    """Sine of x (in radians); calls EM::Sin of the C++ code."""
    ...
def cos(x: ArrayLike) -> Union[float, NDArray]: 
    """Cosine of x (in radians); calls EM::Cos of the C++ code."""
    ...
def tan(x: ArrayLike) -> Union[float, NDArray]: 
    """Tangent of x (in radians); calls EM::Tan of the C++ code."""
    ...
def asin(x: ArrayLike) -> Union[float, NDArray]: 
    """Arc sine of x in [-1,1], in [-pi/2, pi/2]; calls EM::Asin of the C++ code."""
    ...
def acos(x: ArrayLike) -> Union[float, NDArray]: 
    """Arc cosine of x in [-1,1], in [0, pi]; calls EM::Acos of the C++ code."""
    ...
def atan(x: ArrayLike) -> Union[float, NDArray]: 
    """Arc tangent of x, in [-pi/2, pi/2]; calls EM::Atan of the C++ code."""
    ...
def exp(x: ArrayLike) -> Union[float, NDArray]: 
    """Exponential function of x; calls EM::Exp of the C++ code."""
    ...
def log(x: ArrayLike) -> Union[float, NDArray]: 
    """Natural logarithm of x; calls EM::Log of the C++ code."""
    ...
def sinh(x: ArrayLike) -> Union[float, NDArray]: 
    """Hyperbolic sine of x; calls EM::Sinh of the C++ code."""
    ...
def cosh(x: ArrayLike) -> Union[float, NDArray]: 
    """Hyperbolic cosine of x; calls EM::Cosh of the C++ code."""
    ...
def tanh(x: ArrayLike) -> Union[float, NDArray]: 
    """Hyperbolic tangent of x; calls EM::Tanh of the C++ code."""
    ...
def cbrt(x: ArrayLike) -> Union[float, NDArray]: 
    """Cube root of x, also for a negative x; calls EM::Cbrt of the C++ code."""
    ...
def sqrt(x: ArrayLike) -> Union[float, NDArray]: 
    """Square root of x; correctly rounded on every platform; calls std::sqrt of the C++ code."""
    ...
def atan2(y: ArrayLike, x: ArrayLike) -> Union[float, NDArray]: 
    """Arc tangent of y/x in [-pi, pi], with the quadrant of the point (x, y); y is the FIRST argument, as in math.atan2; calls EM::Atan2 of the C++ code."""
    ...
def pow(x: ArrayLike, y: ArrayLike) -> Union[float, NDArray]: 
    """X to the power y; calls EM::Pow of the C++ code."""
    ...
pi:float
"""the float closest to pi, the same as math.pi; defined in python/exudyn/cMath.py."""
maxFloat:float
"""the largest number of the Real of Exudyn's C++ code, 1.7976931348623157e308 for double; -maxFloat is the lowest; for a bound that is never reached, a limit stop on one side."""
epsFloat:float
"""the machine epsilon of the Real of Exudyn's C++ code, the distance from 1 to the next number, 2.220446049250313e-16 for double; the unit in the last place of a number x is about epsFloat*abs(x)."""
def norm(x: ArrayLike) -> float: 
    """The Euclidean norm of a vector, or the Frobenius norm of a matrix: the square root of the sum of the squares, added by math.fsum without rounding before the end; numpy.linalg.norm sums in an order that depends on the BLAS library and the CPU; defined in python/exudyn/cMath.py."""
    ...
