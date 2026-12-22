# ROS 2 DDS Security

| Client enclave | Skill permissions |
| --- | --- |
| `/museum_skill_cli` | Read the catalog and robot state, submit or cancel navigation and speech, query action and stop records, and request a stop. |
| `/museum_skill_observer` | Call `/skills/list_places` and `/skills/get_state` and subscribe to `/skills/robot_state`. |
| Unauthenticated participant | No access to skill endpoints. |

Operator clients in one gateway deployment share its `controller_id` and the associated request ID and record scope. Any authorized operator can query, cancel, or replay another operator's request. A same-ID replay with the original parameters returns the original business record. A same-ID request with changed parameters returns `REQUEST_ID_CONFLICT`. Grant operator credentials only to clients that can share this access. Observer credentials allow the published state snapshot, which can include the current request ID, and the catalog. Action records, stop records, skill control, and gateway parameter services require permissions outside the observer policy.

Choose a ROS domain before creating the keystore. Humble sets the governance domain during `create_keystore` and the permission domain during `generate_artifacts`. Use the same `ROS_DOMAIN_ID` for generation and all participating nodes. The commands below use domain `142`. If the domain changes, create a fresh keystore at a new path and generate new artifacts for that domain.

Create the deployment keystore on the target machine. Keep private keys and generated artifacts out of source control. Give each client access only to its assigned enclave credentials and the required public trust material. Reserve the keystore's CA private keys for artifact generation.

    source /opt/ros/humble/setup.bash
    source install/setup.bash
    export ROS_DOMAIN_ID=142
    KEYSTORE="$HOME/.ros/museum_skill_keystore"
    ros2 security create_keystore "$KEYSTORE"
    ros2 security generate_artifacts \
      --keystore-root-path "$KEYSTORE" \
      --enclaves /museum_skill_gateway /museum_skill_cli /museum_skill_observer \
      --policy-files "$(ros2 pkg prefix museum_skill_gateway)/share/museum_skill_gateway/security/permissions.xml"

The gateway launch file enables DDS Security enforcement by default. Start it in a terminal using the deployment domain.

    source /opt/ros/humble/setup.bash
    source install/setup.bash
    export ROS_DOMAIN_ID=142
    ros2 launch museum_skill_gateway gateway.launch.py \
      security_keystore:="$HOME/.ros/museum_skill_keystore"

In a second terminal, run the operator CLI under its own enclave.

    source /opt/ros/humble/setup.bash
    source install/setup.bash
    export ROS_DOMAIN_ID=142
    export ROS_SECURITY_ENABLE=true
    export ROS_SECURITY_STRATEGY=Enforce
    export ROS_SECURITY_KEYSTORE="$HOME/.ros/museum_skill_keystore"
    export ROS_SECURITY_ENCLAVE_OVERRIDE=/museum_skill_cli
    ros2 run museum_skill_gateway museum_skill_cli

When starting either executable directly with `ros2 run`, set the same `ROS_DOMAIN_ID`, `ROS_SECURITY_ENABLE`, `ROS_SECURITY_STRATEGY` and `ROS_SECURITY_KEYSTORE` in its terminal. Set `ROS_SECURITY_ENCLAVE_OVERRIDE` to `/museum_skill_gateway` for `museum_skill_gateway_node` or `/museum_skill_cli` for the CLI.

All participating ROS nodes must use interface definitions built from the same source version. This release does not support mixed-version or rolling upgrades. Stop the gateway and clients, rebuild `museum_skill_interfaces`, the gateway, CLI and any SDK clients together, then restart them as one deployment. A mismatched Action or Service definition can cause goal-response timeouts or response deserialization errors.

For local mock development without credentials, explicitly opt out and limit discovery to the local machine. Run the CLI in a second terminal with the same local settings.

    ROS_SECURITY_ENABLE=false ROS_LOCALHOST_ONLY=1 \
      ros2 launch museum_skill_gateway gateway.launch.py use_security:=false

    ROS_SECURITY_ENABLE=false ROS_LOCALHOST_ONLY=1 \
      ros2 run museum_skill_gateway museum_skill_cli

## Verify access

Keep the secure mock gateway running. In the operator CLI, use `places`, `state`, `nav exhibit_1`, `speak hello`, `action <request_id>`, `cancel <request_id>`, `stop`, and `stop status <request_id>`. To check the shared operator scope, start a second CLI with the same enclave, submit a navigation from the first, and use the second to query, cancel, and run `nav retry <request_id>` with the first CLI's request ID. Allow enough simulated navigation time for the cancel check. Compare the original goal UUID and dispatch time before and after the replay.

Run the installed access checker after exiting the interactive CLI. Its operator check reads the catalog and state, then probes the parameter write endpoint with an empty update.

    source /opt/ros/humble/setup.bash
    source install/setup.bash
    export ROS_DOMAIN_ID=142
    export ROS_SECURITY_ENABLE=true
    export ROS_SECURITY_STRATEGY=Enforce
    export ROS_SECURITY_KEYSTORE="$HOME/.ros/museum_skill_keystore"
    export ROS_SECURITY_ENCLAVE_OVERRIDE=/museum_skill_cli
    CHECKER="$(ros2 pkg prefix museum_skill_gateway)/share/museum_skill_gateway/security/check_operator_parameter_denial.py"
    python3 "$CHECKER" operator

Run the observer check with its enclave selected. Expect both read services and the state subscription to work. Action submission, targeted cancellation, record queries, stopping, and parameter writes should have no response or be denied during client creation.

    ROS_SECURITY_ENCLAVE_OVERRIDE=/museum_skill_observer \
      python3 "$CHECKER" observer

Run the unauthenticated check against the same gateway and domain. It starts a client without DDS credentials and expects no skill replies or state messages.

    env -u ROS_SECURITY_KEYSTORE -u ROS_SECURITY_ENCLAVE_OVERRIDE ROS_SECURITY_ENABLE=false \
      python3 "$CHECKER" unauthenticated

Run the allowed checks before interpreting denied checks so that a startup or discovery problem cannot be mistaken for an authorization result. When client creation is blocked, check the DDS access log for the denied endpoint. The checker treats any reply from a forbidden service as a failure, including an application-level rejection.
