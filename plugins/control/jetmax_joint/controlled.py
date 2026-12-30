def port_facts(context, entry, enabled, handles=None):
    adapter = entry["ros_adapter"]
    ports = adapter.get("child_ports",[adapter])
    handles = handles or {}
    states = [handles[p["port_id"]].status() if p.get("port_id") in handles else {} for p in ports]
    matches = all(p and p.get("message_type") == spec.get(spec.get("kind", "") + "_type")
                  and p.get("topic") == spec.get("default_endpoint") for p,spec in zip(states,ports))
    scoped = callable(getattr(context.actions, "request_parent_authorization", None)) and all(
        spec.get("kind") == "action" and spec.get("port_id")
        and callable(getattr((handles or {}).get(spec["port_id"]), "send_controlled_goal", None))
        for spec in ports)
    return dict(contract_matches=matches, configured=all(p.get("enabled",p.get("desired_enabled")) is True for p in states),
                type_available=all(p.get("resource_created") is True for p in states),
                endpoint_created=all(p.get("resource_created") is True for p in states),
                server_visible=all(p.get("server_ready") is True for p in states),
                permitted=matches and scoped and enabled is True, scoped_sdk_ready=scoped)


def send_segment(context, client, command_id, port, segment_id, goal, deadline_ns):
    from astrbot_ex.core.environments.command_contract import ControlledGoalRequest, Deadline
    auth = context.actions.request_parent_authorization(command_id, port)
    deadline = Deadline(min(deadline_ns, auth.expires_monotonic_ns), auth.session_id)
    return client.send_controlled_goal(ControlledGoalRequest(auth, segment_id, goal, deadline))
