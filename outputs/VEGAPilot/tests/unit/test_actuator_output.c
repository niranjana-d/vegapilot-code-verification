#include <assert.h>
#include "actuator_output.h"

typedef struct {
    vp_result_t initialize_result;
    vp_result_t write_result;
    vp_result_t safe_result;
    uint32_t initialize_calls;
    uint32_t write_calls;
    uint32_t safe_calls;
    vp_actuator_command_t last_command;
} fake_actuator_t;

static vp_result_t fake_initialize(void *context)
{
    fake_actuator_t *fake = (fake_actuator_t *)context;
    fake->initialize_calls++;
    return fake->initialize_result;
}

static vp_result_t fake_write(void *context,
                              const vp_actuator_command_t *command)
{
    fake_actuator_t *fake = (fake_actuator_t *)context;
    fake->write_calls++;
    fake->last_command = *command;
    return fake->write_result;
}

static vp_result_t fake_force_safe(void *context)
{
    fake_actuator_t *fake = (fake_actuator_t *)context;
    fake->safe_calls++;
    return fake->safe_result;
}

static vp_actuator_interface_t fake_interface(fake_actuator_t *fake)
{
    vp_actuator_interface_t interface = {0};
    interface.context = fake;
    interface.initialize = fake_initialize;
    interface.write = fake_write;
    interface.force_safe = fake_force_safe;
    return interface;
}

static vp_actuator_command_t enabled_command(void)
{
    vp_actuator_command_t command = {0};
    command.enabled = true;
    command.motor_demand[0] = 0.1f;
    command.motor_demand[1] = 0.2f;
    command.motor_demand[2] = 0.3f;
    command.motor_demand[3] = 0.4f;
    return command;
}

static void test_safe_gate_and_fault_latching(void)
{
    fake_actuator_t fake = {0};
    vp_actuator_interface_t interface = fake_interface(&fake);
    vp_actuator_output_t output = VP_ACTUATOR_OUTPUT_INITIALIZER;
    vp_actuator_command_t command = enabled_command();

    assert(vp_actuator_output_initialize(&interface, &output) == VP_RESULT_OK);
    assert(fake.initialize_calls == 1U);
    assert(fake.safe_calls == 1U);
    assert(output.state == VP_ACTUATOR_OUTPUT_SAFE);

    assert(vp_actuator_output_apply(&output, VP_VEHICLE_DISARMED, &command) ==
           VP_RESULT_OK);
    assert(fake.write_calls == 0U);
    assert(fake.safe_calls == 2U);

    assert(vp_actuator_output_apply(&output, VP_VEHICLE_ARMED, &command) ==
           VP_RESULT_OK);
    assert(fake.write_calls == 1U);
    assert(output.state == VP_ACTUATOR_OUTPUT_ACTIVE);
    assert(fake.last_command.enabled);
    assert(fake.last_command.motor_demand[0] == command.motor_demand[0]);
    assert(fake.last_command.motor_demand[1] == command.motor_demand[1]);
    assert(fake.last_command.motor_demand[2] == command.motor_demand[2]);
    assert(fake.last_command.motor_demand[3] == command.motor_demand[3]);

    command.enabled = false;
    assert(vp_actuator_output_apply(&output, VP_VEHICLE_ARMED, &command) ==
           VP_RESULT_OK);
    assert(fake.write_calls == 1U);
    assert(fake.safe_calls == 3U);
    assert(output.state == VP_ACTUATOR_OUTPUT_SAFE);

    command = enabled_command();
    command.motor_demand[2] = 1.01f;
    assert(vp_actuator_output_apply(&output, VP_VEHICLE_ARMED, &command) ==
           VP_RESULT_DATA_INVALID);
    assert(fake.write_calls == 1U);
    assert(fake.safe_calls == 4U);
    assert(output.state == VP_ACTUATOR_OUTPUT_FAULT);

    command = enabled_command();
    assert(vp_actuator_output_apply(&output, VP_VEHICLE_ARMED, &command) ==
           VP_RESULT_NOT_READY);
    assert(fake.write_calls == 1U);
    assert(fake.safe_calls == 5U);
    assert(vp_actuator_output_force_safe(&output) == VP_RESULT_OK);
    assert(output.state == VP_ACTUATOR_OUTPUT_FAULT);
}

static void test_driver_failures_force_safe(void)
{
    fake_actuator_t fake = {0};
    vp_actuator_interface_t interface = fake_interface(&fake);
    vp_actuator_output_t output = VP_ACTUATOR_OUTPUT_INITIALIZER;
    vp_actuator_command_t command = enabled_command();

    assert(vp_actuator_output_initialize(&interface, &output) == VP_RESULT_OK);
    fake.write_result = VP_RESULT_IO_ERROR;
    assert(vp_actuator_output_apply(&output, VP_VEHICLE_ARMED, &command) ==
           VP_RESULT_IO_ERROR);
    assert(fake.safe_calls == 2U);
    assert(output.state == VP_ACTUATOR_OUTPUT_FAULT);

    fake.safe_result = VP_RESULT_IO_ERROR;
    assert(vp_actuator_output_force_safe(&output) == VP_RESULT_IO_ERROR);
    assert(output.state == VP_ACTUATOR_OUTPUT_FAULT);
}

static void test_initialization_and_state_failures(void)
{
    fake_actuator_t fake = {0};
    vp_actuator_interface_t interface = fake_interface(&fake);
    vp_actuator_output_t output = VP_ACTUATOR_OUTPUT_INITIALIZER;
    vp_altitude_mode_runtime_t runtime = {0};
    vp_actuator_command_t command = enabled_command();

    fake.initialize_result = VP_RESULT_IO_ERROR;
    assert(vp_actuator_output_initialize(&interface, &output) ==
           VP_RESULT_IO_ERROR);
    assert(fake.safe_calls == 1U);
    assert(output.state == VP_ACTUATOR_OUTPUT_FAULT);

    fake.initialize_result = VP_RESULT_OK;
    fake.safe_result = VP_RESULT_OK;
    runtime.modes.flight_mode = VP_FLIGHT_MODE_STABILIZE;
    runtime.modes.safety_state = VP_VEHICLE_ARMED;
    assert(vp_actuator_output_recover(&output, &runtime) ==
           VP_RESULT_NOT_READY);
    assert(fake.initialize_calls == 1U);
    assert(fake.safe_calls == 1U);
    assert(output.state == VP_ACTUATOR_OUTPUT_FAULT);

    runtime.altitude_setpoint.initialized = true;
    assert(vp_actuator_output_recover(&output, &runtime) ==
           VP_RESULT_NOT_READY);
    assert(fake.initialize_calls == 1U);
    assert(fake.safe_calls == 1U);

    runtime.modes.safety_state = VP_VEHICLE_DISARMED;
    assert(vp_actuator_output_recover(&output, &runtime) == VP_RESULT_OK);
    assert(fake.initialize_calls == 2U);
    assert(fake.safe_calls == 2U);
    assert(output.state == VP_ACTUATOR_OUTPUT_SAFE);
    assert(vp_actuator_output_initialize(&interface, &output) ==
           VP_RESULT_NOT_READY);
    assert(fake.initialize_calls == 2U);
    assert(vp_actuator_output_apply(&output, (vp_vehicle_safety_state_t)99,
                                    &command) == VP_RESULT_INVALID_ARGUMENT);
    assert(output.state == VP_ACTUATOR_OUTPUT_FAULT);
    assert(fake.safe_calls == 3U);

    fake.safe_result = VP_RESULT_IO_ERROR;
    assert(vp_actuator_output_recover(&output, &runtime) == VP_RESULT_IO_ERROR);
    assert(fake.initialize_calls == 3U);
    assert(fake.safe_calls == 4U);
    assert(output.state == VP_ACTUATOR_OUTPUT_FAULT);
}

static void test_failsafe_events_request_safe_output(void)
{
    fake_actuator_t fake = {0};
    vp_actuator_interface_t interface = fake_interface(&fake);
    vp_actuator_output_t output = VP_ACTUATOR_OUTPUT_INITIALIZER;
    vp_actuator_command_t command = enabled_command();
    vp_failsafe_action_event_t event = {0};

    assert(vp_actuator_output_initialize(&interface, &output) == VP_RESULT_OK);
    assert(vp_actuator_output_apply(&output, VP_VEHICLE_ARMED, &command) ==
           VP_RESULT_OK);
    assert(fake.write_calls == 1U);

    event.arm_inhibit_required = true;
    assert(vp_actuator_output_handle_failsafe_event(&output, &event) ==
           VP_RESULT_OK);
    assert(fake.safe_calls == 2U);
    assert(output.state == VP_ACTUATOR_OUTPUT_SAFE);

    event.arm_inhibit_required = false;
    event.actuator_disarm_required = true;
    fake.safe_result = VP_RESULT_IO_ERROR;
    assert(vp_actuator_output_handle_failsafe_event(&output, &event) ==
           VP_RESULT_IO_ERROR);
    assert(fake.safe_calls == 3U);
    assert(output.state == VP_ACTUATOR_OUTPUT_FAULT);

    event.actuator_disarm_required = false;
    event.mode_transition_applied = true;
    assert(vp_actuator_output_handle_failsafe_event(&output, &event) ==
           VP_RESULT_OK);
    assert(fake.safe_calls == 3U);
}

int main(void)
{
    test_safe_gate_and_fault_latching();
    test_driver_failures_force_safe();
    test_initialization_and_state_failures();
    test_failsafe_events_request_safe_output();
    return 0;
}
