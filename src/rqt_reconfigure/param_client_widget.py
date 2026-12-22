# Copyright (c) 2019 Open Source Robotics Foundation, Inc.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the copyright holder nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
# Author: Gonzalo de Pedro

import array

from python_qt_binding.QtCore import QMargins, QSize, Qt, Signal
from python_qt_binding.QtGui import QFont, QIcon
from python_qt_binding.QtWidgets import (QFileDialog, QFormLayout,
                                         QHBoxLayout, QLabel,
                                         QPushButton, QVBoxLayout,
                                         QWidget)

import rclpy

from rclpy.parameter import Parameter

from rqt_reconfigure import logging

from rqt_reconfigure.param_api import create_param_client

"""
 Editor classes that are not explicitly used within this .py file still need
 to be imported. They are invoked implicitly during runtime.
"""

from rqt_reconfigure.param_editors import (BooleanEditor,  # noqa: F401
                                           DoubleEditor, EDITOR_TYPES,
                                           EditorWidget, IntegerEditor,
                                           StringEditor)

from rqt_reconfigure.text_filter import TextFilter
from rqt_reconfigure.text_filter_widget import TextFilterWidget

import yaml


class ParamClientWidget(QWidget):
    # Represents a widget where users can view and modify ROS params.

    sig_node_disabled_selected = Signal(str)
    sig_node_state_change = Signal(bool)

    def __init__(self, context, node_name):
        """
        Initializaze things.

        :type node_name: str
        """
        super().__init__()
        self._node_grn = node_name
        self._toplevel_treenode_name = node_name

        self._editor_widgets = {}

        self._param_client = create_param_client(
            context.node, node_name, self._handle_param_event
        )

        verticalLayout = QVBoxLayout(self)
        verticalLayout.setContentsMargins(QMargins(0, 0, 0, 0))

        widget_nodeheader = QWidget()
        h_layout_nodeheader = QHBoxLayout(widget_nodeheader)
        h_layout_nodeheader.setContentsMargins(QMargins(0, 0, 0, 0))

        nodename_qlabel = QLabel(self)
        font = QFont('Trebuchet MS, Bold')
        font.setUnderline(True)
        font.setBold(True)
        font.setPointSize(10)
        nodename_qlabel.setFont(font)
        nodename_qlabel.setAlignment(Qt.AlignmentFlag.AlignCenter)
        nodename_qlabel.setText(node_name)
        h_layout_nodeheader.addWidget(nodename_qlabel)

        # Button to close a node.
        icon_disable_node = QIcon.fromTheme('window-close')
        bt_disable_node = QPushButton(icon_disable_node, '', self)
        bt_disable_node.setToolTip('Hide this node')
        bt_disable_node_size = QSize(36, 24)
        bt_disable_node.setFixedSize(bt_disable_node_size)
        bt_disable_node.pressed.connect(self._node_disable_bt_clicked)
        h_layout_nodeheader.addWidget(bt_disable_node)

        filter_widget = QWidget(self)
        filter_h_layout = QHBoxLayout()
        self.text_filter = TextFilter()
        self.text_filter_widget = TextFilterWidget(self.text_filter)
        self.filter_label = QLabel('&Filter param:')
        self.filter_label.setBuddy(self.text_filter_widget)
        filter_h_layout.addWidget(self.filter_label)
        filter_h_layout.addWidget(self.text_filter_widget)
        filter_widget.setLayout(filter_h_layout)

        grid_widget = QWidget(self)
        self.grid = QFormLayout(grid_widget)
        verticalLayout.addWidget(widget_nodeheader)
        verticalLayout.addWidget(filter_widget)
        verticalLayout.addWidget(grid_widget, 1)
        # Again, these UI operation above needs to happen in .ui file.
        try:
            param_names = self._param_client.list_parameters()
            self.add_editor_widgets(
                self._param_client.get_parameters(param_names),
                self._param_client.describe_parameters(param_names)
            )
        except Exception as e:
            logging.warning(
                f'Failed to retrieve parameters from node {self._node_grn}: {e}')

        # Save and load buttons
        button_widget = QWidget(self)
        button_header = QHBoxLayout(button_widget)
        button_header.setContentsMargins(QMargins(0, 0, 0, 0))

        load_button = QPushButton()
        save_button = QPushButton()

        load_button.setIcon(QIcon.fromTheme('document-open'))
        save_button.setIcon(QIcon.fromTheme('document-save'))

        load_button.clicked[bool].connect(self._handle_load_clicked)
        save_button.clicked[bool].connect(self._handle_save_clicked)

        button_header.addWidget(save_button)
        button_header.addWidget(load_button)

        self.text_filter.filter_changed_signal.connect(
            self._filter_key_changed
        )

        self.setMinimumWidth(150)

    def get_node_grn(self):
        return self._node_grn

    def _handle_param_event(
        self, new_parameters, changed_parameters, deleted_parameters
    ):
        # TODO: Think about replacing callback architecture with signals.
        if new_parameters:
            try:
                new_descriptors = self._param_client.describe_parameters(
                    names=[p.name for p in new_parameters]
                )
                self.add_editor_widgets(new_parameters, new_descriptors)
            except Exception as e:
                logging.warning(
                    'Failed to get information about parameters: ' + str(e))

        if changed_parameters:
            self.update_editor_widgets(changed_parameters)
        if deleted_parameters:
            self.remove_editor_widgets(deleted_parameters)

    def _handle_load_clicked(self):
        filename = QFileDialog.getOpenFileName(
            self, self.tr('Load from File'), '.',
            self.tr('YAML file {.yaml} (*.yaml)'))
        if filename[0] != '':
            self.load_param(filename[0])

    def _handle_save_clicked(self):
        filename = QFileDialog.getSaveFileName(
            self, self.tr('Save parameters to file...'), '.',
            self.tr('YAML files {.yaml} (*.yaml)'))
        if filename[0] != '':
            self.save_param(filename[0])

    def save_param(self, filename):
        with open(filename, 'w') as f:
            try:
                parameters = self._param_client.get_parameters(
                    self._param_client.list_parameters()
                )
                # array.array is not plain YAML: save the arrays as lists
                yaml.dump({p.name: p.value.tolist() if isinstance(p.value, array.array)
                           else p.value for p in parameters}, f)
            except Exception as e:
                logging.warning(
                    "Parameter saving wasn't successful because: " + str(e)
                )

    def load_param(self, filename):
        with open(filename, 'r') as f:
            values = {}
            for doc in yaml.safe_load_all(f.read()):
                values.update(self._parameters_in_yaml(doc or {}))
        parameters = [
            rclpy.parameter.Parameter(name=name, value=value)
            for name, value in values.items()
        ]

        try:
            response = self._param_client.set_parameters(parameters)
        except Exception as e:
            logging.warning(
                "Parameter loading wasn't successful"
                f' because: {e}'
            )
            return
        for parameter, result in zip(parameters, response.results):
            if not result.successful:
                logging.warning(
                    f'Parameter {parameter.name} not loaded: {result.reason}')

    def _parameters_in_yaml(self, doc):
        """
        Get the parameters of this node in a YAML document, as a flat dict.

        Two formats are read: the one of save_param, `name: value`, and the
        one of `ros2 param dump` and `--params-file`, with the parameters
        under `<node name>: ros__parameters:`.
        """
        node_name = self._node_grn
        sections = [
            value['ros__parameters'] for key, value in doc.items()
            if isinstance(value, dict) and 'ros__parameters' in value and
            '/' + key.lstrip('/') in (node_name, '/**')
        ]
        if not sections and any(
                isinstance(value, dict) and 'ros__parameters' in value
                for value in doc.values()):
            return {}  # Only the parameters of other nodes
        flat = {}
        for section in sections or [doc]:
            flat.update(_flatten(section))
        return flat

    def collect_paramnames(self, config):
        pass

    def remove_editor_widgets(self, parameters):
        for parameter in parameters:
            if parameter.name not in self._editor_widgets:
                continue
            logging.debug(f'Removing editor widget for {parameter.name}')
            self._editor_widgets[parameter.name].hide(self.grid)
            self._editor_widgets[parameter.name].close()
            del self._editor_widgets[parameter.name]

    def update_editor_widgets(self, parameters):
        for parameter in parameters:
            if parameter.name not in self._editor_widgets:
                continue
            logging.debug(f'Updating editor widget for {parameter.name}')
            self._editor_widgets[parameter.name].update_local(parameter.value)

    def add_editor_widgets(self, parameters, descriptors):
        for parameter, descriptor in zip(parameters, descriptors):
            if Parameter.Type(descriptor.type) not in EDITOR_TYPES:
                continue
            logging.debug(f'Adding editor widget for {parameter.name}')
            editor_widget = EDITOR_TYPES[Parameter.Type(descriptor.type)](
                self._param_client, parameter, descriptor
            )
            self._editor_widgets[parameter.name] = editor_widget
            editor_widget.display(self.grid)

    def display(self, grid):
        grid.addRow(self)

    def get_treenode_names(self):
        return list(self._editor_widgets.keys())

    def _node_disable_bt_clicked(self):
        logging.debug('param_gs _node_disable_bt_clicked')
        self.sig_node_disabled_selected.emit(self._toplevel_treenode_name)

    def close(self):
        self._param_client.close()

        for w in self._editor_widgets.values():
            w.close()

        self.deleteLater()

    def _filter_key_changed(self):
        self._filter_param(self.text_filter.get_text())

    def _filter_param(self, filter_key):
        try:
            param_names = self._param_client.list_parameters()
            param_names_filtered = \
                list(filter(lambda p: filter_key in p, param_names)) if filter_key else param_names
            client_params_remove = self._param_client.get_parameters(
                list(self._editor_widgets.keys()))
            self.remove_editor_widgets(client_params_remove)
            client_params_filtered = self._param_client.get_parameters(
                param_names_filtered
            )
            client_params_desc = self._param_client.describe_parameters(
                param_names_filtered
            )
            self.add_editor_widgets(
                client_params_filtered,
                client_params_desc
            )
        except Exception as e:
            logging.warning('Failed to retrieve parameters from node: ' + str(e))


def _flatten(values, prefix=''):
    """Turn nested dicts, like {'a': {'b': 1}}, into {'a.b': 1}."""
    flat = {}
    for name, value in values.items():
        if isinstance(value, dict):
            flat.update(_flatten(value, f'{prefix}{name}.'))
        else:
            flat[f'{prefix}{name}'] = value
    return flat
