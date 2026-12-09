
import json
import logging
from datetime import datetime, timezone
from pathlib import Path

import pyudev


LOG_DIR = Path.home() / ".robotguard"
LOG_FILE = LOG_DIR / "security.log"
LOCK_FILE = LOG_DIR / "lockdown"


LOG_DIR.mkdir(mode=0o700, parents=True, exist_ok=True)

logging.basicConfig(
    level=logging.INFO,
    format="%(message)s",
    handlers=[
        logging.FileHandler(LOG_FILE),
        logging.StreamHandler()
    ]
)

logger = logging.getLogger("RobotGuard")


def log_event(event, severity, **details):
    entry = {
        "timestamp": datetime.now(timezone.utc).isoformat(),
        "module": "USB_SECURITY",
        "event": event,
        "severity": severity,
        **details
    }

    logger.info(json.dumps(entry))


def trigger_lockdown(device_info):
    LOCK_FILE.touch(mode=0o600, exist_ok=True)

    log_event(
        "LOCKDOWN_REQUESTED",
        "CRITICAL",
        device=device_info,
        action="Mission lockdown requested"
    )


def get_device_info(device):
    return {
        "vendor_id": device.get("ID_VENDOR_ID", "unknown"),
        "product_id": device.get("ID_MODEL_ID", "unknown"),
        "vendor": device.get("ID_VENDOR", "unknown"),
        "model": device.get("ID_MODEL", "unknown"),
        "serial": device.get("ID_SERIAL_SHORT", "unknown"),
        "path": device.sys_path
    }


def monitor_usb():
    context = pyudev.Context()

    monitor = pyudev.Monitor.from_netlink(context)
    monitor.filter_by(
        subsystem="usb",
        device_type="usb_device"
    )
    monitor.start()

    log_event("MONITOR_STARTED", "INFO")

    for device in iter(monitor.poll, None):

        if device.action != "add":
            continue

        device_info = get_device_info(device)

        log_event(
            "USB_INSERTION_DETECTED",
            "WARNING",
            device=device_info
        )

        trigger_lockdown(device_info)


if __name__ == "__main__":
    try:
        monitor_usb()
    except KeyboardInterrupt:
        log_event("MONITOR_STOPPED", "INFO")
    except Exception as error:
        log_event(
            "MONITOR_ERROR",
            "CRITICAL",
            error=str(error)
        )
        raise
