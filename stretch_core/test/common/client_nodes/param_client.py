import rclpy
from rclpy.node import Node
from rcl_interfaces.srv import GetParameters, ListParameters, SetParameters
from rclpy.parameter import Parameter
from rcl_interfaces.msg import Parameter as ParameterMsg

class ParamClient(Node):
    """
    A common test node to change parameters on the stretch_driver.
    Useful for dynamically switching modes or timeouts during tests.
    """
    def __init__(self, name='test_param_client'):
        super().__init__(name)
        self.client = self.create_client(SetParameters, '/stretch_driver/set_parameters')
        if not self.client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("Service /stretch_driver/set_parameters not available")
        self.get_client = self.create_client(GetParameters, '/stretch_driver/get_parameters')
        if not self.get_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("Service /stretch_driver/get_parameters not available")
        self.list_client = self.create_client(ListParameters, '/stretch_driver/list_parameters')
        if not self.list_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("Service /stretch_driver/list_parameters not available")

    def list_driver_parameters(self, prefix):
        """
        Lists the names of the stretch driver's parameters under `prefix` (e.g. 'joint_mode'),
        blocking until complete. Returns None if the service call fails.
        """
        req = ListParameters.Request()
        req.prefixes = [prefix]
        req.depth = ListParameters.Request.DEPTH_RECURSIVE

        future = self.list_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

        res = future.result()
        if res is None:
            return None
        return list(res.result.names)

    def get_parameters(self, names):
        """
        Reads parameters from the stretch driver and blocks until complete.
        Returns a dict of name -> value, omitting parameters the driver has not declared.
        Returns None if the service call fails.
        """
        req = GetParameters.Request()
        req.names = list(names)

        future = self.get_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

        res = future.result()
        if res is None:
            return None
        values = {}
        for name, msg in zip(names, res.values):
            value = Parameter.from_parameter_msg(
                ParameterMsg(name=name, value=msg)).value
            if value is not None:
                values[name] = value
        return values

    def set_driver_parameters(self, values):
        """
        Sets several parameters on the stretch driver in one request and blocks until complete.
        `values` is a dict of name -> value. Returns the names that failed to set (empty on
        success), or all of them if the service call fails.
        """
        req = SetParameters.Request()
        req.parameters = [Parameter(name, value=value).to_parameter_msg() for name, value in values.items()]

        future = self.client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

        res = future.result()
        if res is None:
            return list(values)
        return [name for name, result in zip(values, res.results) if not result.successful]

    def set_parameter(self, name, value):
        """
        Sets a parameter on the stretch driver and blocks until complete.
        Returns True if successful, False otherwise.
        """
        req = SetParameters.Request()
        req.parameters = [Parameter(name, value=value).to_parameter_msg()]
        
        future = self.client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        
        res = future.result()
        if res is not None and len(res.results) > 0 and res.results[0].successful:
            return True
        return False
