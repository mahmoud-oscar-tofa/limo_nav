"""Registry of the functions the server exposes to clients.

Mark a method with ``@expose(...)``; the registry reads its name, parameters
(from the type hints and defaults) and docstring, so clients can list and call it.
"""
import inspect
from dataclasses import dataclass
from typing import Any, Callable

_TYPE_NAMES = {float: "float", int: "int", bool: "bool", str: "str"}
_TRUE = {"1", "true", "yes", "on"}
_FALSE = {"0", "false", "no", "off"}


class Unavailable(RuntimeError):
    """Data or hardware is not available right now, e.g. no sensor message received yet."""


class BadArgs(ValueError):
    """The client passed unknown, missing or wrongly typed arguments."""


def expose(category: str, readonly: bool = False):
    """Make a method callable by clients. ``readonly`` functions can also be streamed."""
    def mark(fn):
        fn._expose = {"category": category, "readonly": readonly}
        return fn
    return mark


@dataclass
class Func:
    name: str
    fn: Callable[..., Any]
    category: str
    readonly: bool
    doc: str
    params: list

    def describe(self) -> dict:
        return {"name": self.name, "category": self.category, "readonly": self.readonly,
                "doc": self.doc, "params": self.params}

    def call(self, kwargs: dict) -> Any:
        known = {p["name"]: p for p in self.params}
        unknown = sorted(set(kwargs) - set(known))
        if unknown:
            raise BadArgs(f"{self.name}() has no argument(s) {', '.join(unknown)}")
        missing = [p["name"] for p in self.params if p["required"] and p["name"] not in kwargs]
        if missing:
            raise BadArgs(f"{self.name}() is missing argument(s) {', '.join(missing)}")
        return self.fn(**{k: _coerce(k, v, known[k]["type"]) for k, v in kwargs.items()})


def _coerce(name: str, value: Any, type_name: str) -> Any:
    try:
        if type_name == "bool":
            if isinstance(value, str):
                if value.lower() in _TRUE:
                    return True
                if value.lower() in _FALSE:
                    return False
                raise ValueError
            return bool(value)
        if type_name in ("float", "int", "str"):
            return {"float": float, "int": int, "str": str}[type_name](value)
    except (TypeError, ValueError):
        raise BadArgs(f"{name} must be {type_name}, got {value!r}") from None
    return value


class Registry:
    """All ``@expose`` methods of the given objects, in definition order."""

    def __init__(self, *providers):
        self.funcs: dict = {}
        for obj in providers:
            for attr, member in vars(type(obj)).items():
                meta = getattr(member, "_expose", None)
                if meta is not None:
                    self.funcs[attr] = _build(attr, getattr(obj, attr), meta)

    def describe(self) -> list:
        return [f.describe() for f in self.funcs.values()]


def _build(name: str, bound: Callable, meta: dict) -> Func:
    params = []
    for p in inspect.signature(bound).parameters.values():
        required = p.default is inspect.Parameter.empty
        params.append({"name": p.name, "type": _TYPE_NAMES.get(p.annotation, "any"),
                       "default": None if required else p.default, "required": required})
    return Func(name, bound, meta["category"], meta["readonly"], inspect.getdoc(bound) or "", params)
