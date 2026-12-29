"""Structured logging configuration for CLI and runtime entry points."""

from __future__ import annotations

import logging.config


def configure_logging(*, level: str = "INFO") -> None:
    """Configure deterministic, dependency-free logging via dictConfig."""
    logging.config.dictConfig(
        {
            "version": 1,
            "disable_existing_loggers": False,
            "formatters": {
                "standard": {
                    "format": "%(asctime)s %(levelname)s %(name)s %(message)s",
                    "datefmt": "%Y-%m-%dT%H:%M:%S%z",
                },
            },
            "handlers": {
                "stderr": {
                    "class": "logging.StreamHandler",
                    "formatter": "standard",
                    "stream": "ext://sys.stderr",
                },
            },
            "loggers": {
                "dcs_ai_pilot": {
                    "handlers": ["stderr"],
                    "level": level.upper(),
                    "propagate": False,
                },
            },
        }
    )
