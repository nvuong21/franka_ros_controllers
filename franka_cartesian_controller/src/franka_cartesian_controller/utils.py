import rospy

# persistent:  a client stays connected to a service.
# Otherwise, a client normally does a lookup and reconnects to a service each time.
# This greatly improve performance for repeated request
def create_service(service_name, service_type, persistent=False, timeout=5):
    rospy.logdebug(f"Try to connect to {service_name} service")
    rospy.wait_for_service(service_name, timeout=timeout)
    rospy.logdebug(f"Initialized {service_name} service")
    return rospy.ServiceProxy(service_name, service_type, persistent=persistent)
