#include <runtime/external/average_source.hpp>
#include <runtime/external/input_manager.hpp>

class MockAverageSource : public AverageSource
{
public:
    MockAverageSource(InputManager &input_manager, AutopilotNumericalInput input);

    float get_current_average() override;

private:
    InputManager &input_manager;

    AutopilotNumericalInput input;
};
