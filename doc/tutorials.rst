Tutorial
========

This tutorial changes the background color of `turtlesim <https://docs.ros.org/en/rolling/p/turtlesim/>`_ while it runs,
then writes a node with parameters for ``rqt_reconfigure``, and saves and loads its parameters.

.. code-block:: console

   $ sudo apt install ros-rolling-rqt-reconfigure ros-rolling-turtlesim

Open a new terminal for each command that keeps running, and source ROS 2 in each one.

1. Start turtlesim and rqt_reconfigure
--------------------------------------

.. code-block:: console

   $ ros2 run turtlesim turtlesim_node

.. code-block:: console

   $ ros2 run rqt_reconfigure rqt_reconfigure

Press ``Refresh``: ``turtlesim`` appears in the list, next to ``rqt_gui_py_node_<number>``, the node of ``rqt_reconfigure`` itself.
Click ``turtlesim``:

.. image:: images/turtlesim.png
   :alt: rqt_reconfigure showing the parameters of turtlesim
   :width: 700

``background_r``, ``background_g`` and ``background_b`` have a slider, because turtlesim gives them a range, from 0 to 255.
``qos_overrides.*`` are read only: they can only be set when the node starts. Only ``depth`` is grayed out, but none of them can be changed.

2. Change the background color
------------------------------

In the text box of ``background_r``, type ``255`` and press ``Enter``.
The background of turtlesim turns from blue to pink. The node has the new value:

.. code-block:: console

   $ ros2 param get /turtlesim background_r
   Integer value is: 255

It works the other way too. Change a parameter from the command line:

.. code-block:: console

   $ ros2 param set /turtlesim background_g 255
   Set parameter successful

The slider and the text box of ``background_g`` move to 255 at once, and the background turns white.

3. Write a node with parameters
-------------------------------

The controls of ``rqt_reconfigure`` come from the descriptors of the parameters.
Save this node as ``params_demo.py``:

.. code-block:: python

   import rclpy
   from rclpy.executors import ExternalShutdownException
   from rclpy.node import Node
   from rcl_interfaces.msg import FloatingPointRange, IntegerRange, ParameterDescriptor


   class ParamsDemo(Node):

       def __init__(self):
           super().__init__('params_demo')
           self.declare_parameter('enabled', True)
           self.declare_parameter('rate', 10, ParameterDescriptor(
               description='Publish rate, in Hz',
               integer_range=[IntegerRange(from_value=1, to_value=100, step=1)]))
           self.declare_parameter('gain', 0.5, ParameterDescriptor(
               description='Gain of the controller',
               floating_point_range=[FloatingPointRange(from_value=0.0, to_value=2.0)]))
           self.declare_parameter('offset', 0.0)
           self.declare_parameter('frame_id', 'base_link')
           self.declare_parameter('model', 'v1', ParameterDescriptor(read_only=True))
           self.add_post_set_parameters_callback(self.on_set)

       def on_set(self, parameters):
           for parameter in parameters:
               self.get_logger().info(f'{parameter.name}: {parameter.value}')


   def main():
       try:
           with rclpy.init():
               rclpy.spin(ParamsDemo())
       except (KeyboardInterrupt, ExternalShutdownException):
           pass


   if __name__ == '__main__':
       main()

Start it:

.. code-block:: console

   $ python3 params_demo.py

In ``rqt_reconfigure``, press ``Refresh``, click ``turtlesim`` to hide it, and click ``params_demo``:

.. image:: images/params_demo.png
   :alt: rqt_reconfigure showing the parameters of params_demo
   :width: 700

* ``enabled`` is a ``bool``: a check box.
* ``rate`` and ``gain`` have a range: a slider, with the minimum and the maximum.
  Hover over their names to see their description.
* ``offset`` has no range: only a text box.
* ``model`` is read only: it can't be changed.

Move the slider of ``gain`` to about 1.5, or type ``1.5`` in its text box and press ``Enter``.
The node prints the new value:

.. code-block:: console

   [INFO] [1796672747.934265580] [params_demo]: gain: 1.5

Right click ``rate``, and choose ``Set to Maximum``: ``rate`` is now 100.

4. Save and load the parameters
-------------------------------

Click the first button at the top left of ``/params_demo``, and save the parameters as ``params_demo.yaml``.
The file has all the parameters of the node:

.. code-block:: yaml

   enabled: true
   frame_id: base_link
   gain: 1.5
   model: v1
   offset: 0.0
   rate: 100
   start_type_description_service: true
   use_sim_time: false

Stop ``params_demo.py`` with ``Ctrl+C``, and start it again: its parameters are back to their defaults.

.. code-block:: console

   $ ros2 param get /params_demo gain
   Double value is: 0.5

Click the second button at the top left of ``/params_demo``, and open ``params_demo.yaml``.
The node prints the parameters that it accepted.
``model`` and ``start_type_description_service`` are refused, because they are read only: ``rqt_reconfigure`` prints a warning for each one.

.. code-block:: console

   [INFO] [1796672976.734347121] [params_demo]: enabled: True
   [INFO] [1796672976.734649789] [params_demo]: frame_id: base_link
   [INFO] [1796672976.734839704] [params_demo]: gain: 1.5
   [INFO] [1796672976.735005664] [params_demo]: offset: 0.0
   [INFO] [1796672976.735159912] [params_demo]: rate: 100
   [INFO] [1796672976.735311188] [params_demo]: use_sim_time: False

.. code-block:: console

   $ ros2 param get /params_demo gain
   Double value is: 1.5
