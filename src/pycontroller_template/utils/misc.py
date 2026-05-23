# Copyright (c) 2022-2023, The ORBIT Project Developers.
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""General Purpose Utilities."""

import time
from functools import wraps
from typing import Callable


class Throttle:
    """Decorator or Class that prevents a function from being called more than once every time period.

    Example:
    As decorator:
        >>> @Throttle(1.0)
        >>> def foo():
        >>>     print("foo")
        >>> for _ in range(1000):
        >>>     foo()

    As class:
        >>> throttle = Throttle(1.0)
        >>> for _ in range(1000):
        >>>     throttle.rate_limit(lambda: print("foo"))

    """

    def __init__(self, throttle_period: float = 0):
        """Initializes the class

        Args:
            throttle_period: The time period [s] to throttle the function call. Defaults to 0."""
        self._throttle_period = throttle_period
        self._time_of_last_call = 0

    def rate_limit(self, func: Callable, *args, **kwargs) -> None:
        """Prevents a function from being called more than once every time period.

        Args:
            func: The function to throttle.
            args: The arguments to pass to the function.
            kwargs: The keyword arguments to pass to the function.
        """
        now = time.time()
        time_since_last_call = now - self._time_of_last_call
        if time_since_last_call > self._throttle_period:
            self._time_of_last_call = now
            return func(*args, **kwargs)
        return None

    def __call__(self, func: Callable) -> Callable:
        """Prevents a function from being called more than once every time period.

        This should be used as a decorator.

        Args:
            func: The function to throttle.

        Returns:
            The wrapped function.
        """

        @wraps(func)
        def wrapper(*args, **kwargs):
            return self.rate_limit(func, *args, **kwargs)

        return wrapper
