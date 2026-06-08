from typing import Union, List

try:
    import pyvisa
    from pymeasure.instruments.newport import ESP300
    from pymeasure.instruments.newport.esp300 import Axis
except ImportError as e:
    raise ImportError(
        "The ESP300 plugin requires 'pyvisa', 'pyvisa-py', and 'pymeasure'. "
        "Install with: pip install pymodaq_plugins_newport[ESP300]"
    ) from e

from pymodaq.control_modules.move_utility_classes import (
    DAQ_Move_base, main, comon_parameters_fun, DataActuatorType, DataActuator,
)
from pymodaq.utils.daq_utils import ThreadCommand
from pymodaq.utils.parameter import Parameter

# Import triggers @GlobalConfig.register() for the Newport plugin config
# from pymodaq_plugins_newport.daq_move_plugins.config import Config  # noqa
from pymodaq_utils.config import GlobalConfig


# ── Module-level config loading ───────────────────────────────────────────────

def _load_esp300_config() -> tuple[List[str], List[str]]:
    """Load axis labels and units from the Newport plugin config file.

    Falls back to three generic 'mm' axes if the config is unavailable.
    Config is stored under [[ESP300.axes]] in pymodaq.toml.
    """
    try:
        axes_list = GlobalConfig()['pymodaq', 'ESP300', 'axes']
        labels = [ax['label'] for ax in axes_list]
        units = [ax['units'] for ax in axes_list]
        return labels, units
    except Exception:
        return ['Axis1', 'Axis2', 'Axis3'], ['mm', 'mm', 'mm']


def _list_serial_resources() -> List[str]:
    """Return available serial VISA resources (cross-platform).

    On Linux: 'ASRL/dev/ttyUSB0::INSTR', on Windows: 'ASRL3::INSTR'.
    Requires the user to be in the 'dialout' group on Linux:
        sudo usermod -aG dialout $USER  (then log out/in)
    """
    try:
        rm = pyvisa.ResourceManager()
        return [r for r in rm.list_resources() if r.startswith('ASRL')]
    except Exception:
        return []


_axis_names, _units = _load_esp300_config()
_serial_resources = _list_serial_resources()
_default_resource = _serial_resources[0] if _serial_resources else ''


# ── Plugin class ──────────────────────────────────────────────────────────────

class DAQ_Move_Newport_ESP300(DAQ_Move_base):
    """PyMoDAQ plugin for the Newport ESP300 3-axis motion controller.

    Uses PyMeasure (pymeasure.instruments.newport.ESP300) as the hardware
    backend.

    Axis labels and units are user-configurable without editing this file:
    edit the [[ESP300.axes]] entries in the Newport plugin config file:
      - system-wide : /etc/.pymodaq/config/pymodaq.toml
      - user override: ~/.pymodaq/config/pymodaq.toml

    The order of [[ESP300.axes]] entries maps to controller axes 1, 2, 3
    (ESP300.x, .y, .phi in PyMeasure).

    Note: closing the stage sends a 'Motor OFF' (MF) command to all axes via
    PyMeasure's shutdown(). Disable this behaviour by overriding close() if
    needed.

    Attributes
    ----------
    controller : ESP300
        PyMeasure ESP300 instrument object (shared across slave instances).
    """

    _controller_units: Union[str, List[str]] = _units
    is_multiaxes = True
    _axis_names: List[str] = _axis_names
    _epsilon: Union[float, List[float]] = 0.001
    data_actuator_type = DataActuatorType.DataActuator

    params = [
        {'title': 'Controller Info:', 'name': 'controller_id',
         'type': 'str', 'value': '', 'readonly': True},
        {'title': 'VISA Resource:', 'name': 'visa_resource',
         'type': 'list', 'limits': _serial_resources, 'value': _default_resource},
        {'title': 'Baud Rate:', 'name': 'baud_rate',
         'type': 'list', 'limits': [19200, 9600, 38400, 115200], 'value': 19200},
        {'title': 'Axis Info:', 'name': 'axis_info', 'type': 'group', 'children': [
            {'title': 'Left limit:', 'name': 'left_limit',
             'type': 'float', 'value': 0.0, 'readonly': True},
            {'title': 'Right limit:', 'name': 'right_limit',
             'type': 'float', 'value': 0.0, 'readonly': True},
        ]},
    ] + comon_parameters_fun(is_multiaxes, axis_names=_axis_names, epsilon=_epsilon)

    # ── Internal helpers ──────────────────────────────────────────────────────

    def ini_attributes(self):
        self.controller: ESP300 = None

    @property
    def _pymeasure_axes(self) -> List[Axis]:
        """PyMeasure Axis objects ordered to match _axis_names (index 0 = axis 1)."""
        return [self.controller.x, self.controller.y, self.controller.phi]

    @property
    def _current_axis(self) -> Axis:
        """Return the PyMeasure Axis for the axis currently selected in the GUI."""
        idx = self._axis_names.index(self.axis_value)
        return self._pymeasure_axes[idx]

    def _refresh_axis_info(self):
        """Update the read-only axis info fields in the settings tree."""
        axis = self._current_axis
        self.settings['axis_info', 'left_limit'] = axis.left_limit
        self.settings['axis_info', 'right_limit'] = axis.right_limit

    # ── DAQ_Move_base interface ───────────────────────────────────────────────

    def ini_stage(self, controller=None):
        """Open communication with the ESP300 (master) or reuse an existing
        connection (slave, when several axes share one controller instance).

        Parameters
        ----------
        controller : ESP300 or None
            Existing controller passed by PyMoDAQ in slave mode.

        Returns
        -------
        info : str
        initialized : bool
        """
        new_controller = (
            ESP300(self.settings['visa_resource'],
                   baud_rate=self.settings['baud_rate'])
            if controller is None else None
        )
        self.controller = self.ini_stage_init(
            old_controller=controller,
            new_controller=new_controller,
        )

        try:
            self._refresh_axis_info()
            controller_id = f"Newport ESP300 @ {self.settings['visa_resource']}"
            self.settings['controller_id'] = controller_id
            info = controller_id
            initialized = True
        except Exception as exc:
            info = f"Initialization failed: {exc}"
            initialized = False

        return info, initialized

    def commit_settings(self, param: Parameter):
        """React to live parameter changes.

        Axis selection triggers a refresh of the axis info display.
        Changes to visa_resource or baud_rate require a full re-initialisation.
        """
        if param.name() == 'axis':
            self._refresh_axis_info()

    def close(self):
        """Close the controller connection.

        Calls ESP300.shutdown() which sends 'Motor OFF' (MF) to all axes
        before closing the serial port.
        """
        if self.controller is not None:
            self.controller.shutdown()
            self.controller = None

    def get_actuator_value(self) -> DataActuator:
        """Query and return the current position of the selected axis."""
        pos = DataActuator(data=self._current_axis.position)
        return self.get_position_with_scaling(pos)

    def move_abs(self, value: DataActuator):
        """Move the selected axis to an absolute position.

        Parameters
        ----------
        value : DataActuator
            Target position in controller units (after scaling).
        """
        value = self.check_bound(value)
        self.target_value = value
        value = self.set_position_with_scaling(value)
        # PyMeasure position setter sends 'nPA<value>' to the controller
        self._current_axis.position = value.value()

    def move_rel(self, value: DataActuator):
        """Move the selected axis by a relative amount.

        Implemented as an absolute move because PyMeasure's ESP300 driver
        only exposes absolute positioning. The current hardware position is
        read before computing the target to avoid accumulated drift.

        Parameters
        ----------
        value : DataActuator
            Relative displacement in controller units (after scaling).
        """
        value = self.check_bound(self.current_position + value) - self.current_position
        self.target_value = value + self.current_position
        value = self.set_position_relative_with_scaling(value)
        # Read hardware position to avoid drift from stale cached value
        current_hw = self._current_axis.position
        self._current_axis.position = current_hw + value.value()

    def move_home(self):
        """Execute the homing sequence for the selected axis (OR1 command)."""
        self._current_axis.home()

    def stop_motion(self):
        """Send an immediate stop command to the selected axis (nST command).

        PyMeasure's ESP300 driver does not expose a stop method, so the raw
        command is written directly to the controller.
        """
        axis_number = self._axis_names.index(self.axis_value) + 1  # 1-indexed
        self.controller.write(f"{axis_number}ST")
        self.emit_status(ThreadCommand('Update_Status', ['Motion stopped']))


if __name__ == '__main__':
    main(__file__, init=False)
