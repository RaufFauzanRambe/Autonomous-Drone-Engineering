"""Central logging configured from logging_config.yaml."""

from __future__ import annotations

import logging
import logging.handlers
from pathlib import Path

import yaml

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent / "logging_config.yaml"


def setup_logging(config: dict | str | Path | None = None,
                  log_file: str | Path | None = None) -> logging.Logger:
    """Configure and return the 'ade' logger.

    ``config`` accepts a dict, a path to a YAML file, or None (defaults).
    Mirrors dictConfig semantics with sane fallbacks.
    """
    if isinstance(config, (str, Path)):
        config = yaml.safe_load(Path(config).read_text(encoding="utf-8"))
    elif config is None:
        config = yaml.safe_load(DEFAULT_CONFIG_PATH.read_text(encoding="utf-8"))
    config = dict(config or {})

    version = config.get("version", 1)
    if version != 1:
        raise ValueError(f"unsupported logging config version: {version}")

    root = logging.getLogger()
    for handler in list(root.handlers):
        root.removeHandler(handler)

    formatters = {}
    for name, fmt in (config.get("formatters") or {}).items():
        formatters[name] = logging.Formatter(
            fmt=fmt.get("format", "%(levelname)s %(message)s"),
            datefmt=fmt.get("datefmt"))

    handlers = []
    for name, hcfg in (config.get("handlers") or {}).items():
        handler_type = hcfg.get("class", "logging.StreamHandler")
        if handler_type.endswith("RotatingFileHandler"):
            path = log_file if log_file is not None else hcfg.get("filename", "ade.log")
            Path(path).parent.mkdir(parents=True, exist_ok=True)
            handler = logging.handlers.RotatingFileHandler(
                Path(path),
                maxBytes=int(hcfg.get("maxBytes", 1_000_000)),
                backupCount=int(hcfg.get("backupCount", 3)))
        else:
            handler = logging.StreamHandler()
        handler.setLevel(getattr(logging, hcfg.get("level", "INFO")))
        handler.setFormatter(formatters.get(hcfg.get("formatter"),
                                            logging.Formatter()))
        handlers.append((name, handler, hcfg))

    root.setLevel(logging.DEBUG)
    attached = set()
    for logger_name, lcfg in (config.get("loggers") or {}).items():
        logger = logging.getLogger(logger_name)
        logger.setLevel(getattr(logging, lcfg.get("level", "INFO")))
        for name, handler, hcfg in handlers:
            if name in lcfg.get("handlers", []):
                logger.addHandler(handler)
                attached.add(name)
        if not lcfg.get("propagate", True):
            logger.propagate = False

    # Handlers referenced only at root level attach to root.
    for name, handler, hcfg in handlers:
        if name not in attached:
            root.addHandler(handler)

    return logging.getLogger("ade")


def get_logger(name: str) -> logging.Logger:
    """Child logger under the 'ade' namespace."""
    return logging.getLogger(f"ade.{name}")
