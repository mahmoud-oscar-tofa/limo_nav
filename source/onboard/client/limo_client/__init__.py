"""Client for the LIMO function server: list the robot's functions and call them."""
from .client import DEFAULT_URL, LimoClient, LimoError

__version__ = "0.1.0"
__all__ = ["DEFAULT_URL", "LimoClient", "LimoError"]
