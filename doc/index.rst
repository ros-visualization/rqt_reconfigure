rqt_reconfigure
===============

``rqt_reconfigure`` shows the parameters of the running ROS 2 nodes, and changes them while the nodes run.
It is an `rqt <https://docs.ros.org/en/rolling/p/rqt/>`_ plugin: it runs in its own window, or inside ``rqt`` next to other plugins.

.. code-block:: console

   $ sudo apt install ros-rolling-rqt-reconfigure
   $ ros2 run rqt_reconfigure rqt_reconfigure

Press ``Refresh`` to list the nodes, and click a node to see its parameters:

.. image:: images/turtlesim.png
   :alt: rqt_reconfigure showing the parameters of turtlesim
   :width: 700

Follow :doc:`tutorials` to change the color of turtlesim, and to write a node with parameters for ``rqt_reconfigure``.

.. toctree::
   :maxdepth: 2

   self
   tutorials
   Package information </standards>

1. Running it
-------------

* ``ros2 run rqt_reconfigure rqt_reconfigure`` opens ``rqt_reconfigure`` in its own window.
* ``rqt -s rqt_reconfigure`` does the same, from ``rqt``.
* ``rqt`` opens ``rqt``: add ``rqt_reconfigure`` from ``Plugins > Configuration > Dynamic Reconfigure``.

The names of nodes can be given on the command line, like ``ros2 run rqt_reconfigure rqt_reconfigure /turtlesim``, to open them at startup.
See :ref:`Known issues`: today these nodes are usually not found at startup.

2. How it works
---------------

.. image:: images/how_it_works.svg
   :alt: rqt_reconfigure calls the parameter services of the node, and listens to /parameter_events.

``rqt_reconfigure`` uses the parameter services that every node has, unless the node is created with the option ``start_parameter_services`` set to false:

* it lists the nodes that have a ``list_parameters`` service;
* when a node is selected, it reads its parameters with ``list_parameters``, ``get_parameters`` and ``describe_parameters``;
* when a value is changed, it sends it with ``set_parameters``;
* it listens to ``/parameter_events``: parameters that are changed by others, like ``ros2 param set``, and parameters that are declared or undeclared, are shown at once.

Each call waits at most 1 second: the node must be spinning to answer.

3. Choosing the nodes
---------------------

The left side lists the nodes, as a tree of their namespaces: ``/robot1/camera`` is ``camera`` inside ``robot1``.
``Expand all`` and ``Collapse all`` open and close all the namespaces.

* ``Refresh`` adds the new nodes, and removes the nodes that are gone.
  Nodes are not added on their own: press ``Refresh`` when a node starts.
* ``Filter key`` shows only the nodes whose full name matches it, as a regular expression: ``robot1``, ``^/robot1/``, ``camera$``.
* Click a node to show its parameters on the right, and click it again to hide them.
  Several nodes can be shown at the same time, one below the other.
  The ``x`` button next to the name of a node also hides it.

.. image:: images/two_nodes.png
   :alt: rqt_reconfigure showing two nodes with the same name in two namespaces
   :width: 700

The list also shows the node of ``rqt_reconfigure`` itself, ``rqt_gui_py_node_<number>``.

4. Changing parameters
----------------------

Each parameter has a row, with a control for its type:

* ``bool``: a check box.
* ``integer`` and ``double``: a text box, and a slider between the minimum and maximum, if the parameter has an ``integer_range`` or ``floating_point_range``.
  A value out of the range is not sent: the text box keeps it, but the node keeps its old value.
* ``string``: a text box.
* Arrays: a text box with the array, like ``[1.0, 2.0, 3.0]`` or ``['a', 'b']``.

A new value is sent when ``Enter`` is pressed, when the text box loses the focus, or when the slider is released.
If the node refuses it, the old value comes back, and a warning is printed in the terminal, like:

.. code-block:: console

   [WARN] [rqt_reconfigure]: Failed to set parameters for node: offset must be >= 0

More from the descriptor of the parameter:

* Read only parameters can't be changed.
* The description is the tooltip of the row.
* Right click the name of a parameter for more actions:
  ``Set to Maximum`` and ``Set to Minimum`` for numbers with a range, and ``Set to Empty String`` for strings.

``Filter param`` shows only the parameters whose name contains the text: ``rate`` shows ``rate`` and ``frame_rate``.

5. Saving and loading
---------------------

The two buttons at the top left of a node save its parameters to a YAML file, and load them from one.
The first one saves, the second one loads.

The file has one line for each parameter:

.. code-block:: yaml

   enabled: true
   frame_id: base_link
   gain: 1.5
   rate: 10

Loading a file sets all its parameters on the node, in one call.
Parameters that the node refuses, like the read only ones, are skipped without a warning.

This is not the format of ``ros2 param dump``, nor of the ``--params-file`` of a node: those files start with the name of the node, and ``ros__parameters``.
``rqt_reconfigure`` can't load them.

6. Saved settings
-----------------

When ``rqt_reconfigure`` closes, it saves the ``Filter key``, the expanded namespaces, the selected nodes and the size of the two sides.
They are restored the next time, but see :ref:`Known issues`: only the ``Filter key`` and the size of the sides are restored today.

.. _Known issues:

7. Known issues
---------------

* At startup, ``rqt_reconfigure`` lists the nodes before it has discovered them: the list is empty.
  So the nodes given on the command line are not opened, with the warning ``Could not find a dynamic reconfigure client named '/turtlesim'``,
  and the expanded namespaces and the selected nodes of the last session are lost.
  Press ``Refresh``, and select the nodes.
* Arrays of booleans can't be changed: ``[False, True]`` is refused, with a ``JSONDecodeError`` in the terminal.
* ``Set to Empty String`` on an array fails with ``ValueError: Type '8' and value '[]' do not agree``.
* ``Set to Maximum`` and ``Set to Minimum`` are offered for a ``double`` without a range, and fail with ``AttributeError: 'DoubleEditor' object has no attribute '_max'``.
* Saving a node with an array of integers or doubles writes it as ``!!python/object/apply:array.array``.
  Loading this file fails, and none of its parameters are set.
* Arrays of bytes can't be changed: ``[1, 2]`` fails with ``ValueError``.
* Errors are printed in the terminal, not in the message area at the bottom of the window.
* Read only strings and arrays look like normal text boxes: they are not grayed out, but they can't be changed.
