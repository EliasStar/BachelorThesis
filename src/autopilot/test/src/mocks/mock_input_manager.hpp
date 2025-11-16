#include <unordered_map>
#include <runtime/external/input_manager.hpp>

using namespace std;

class MockInputManager : public InputManager
{
public:
    void reset();
    void tick_and_print_inputs();

    void set_numerical_input(AutopilotNumericalInput input, const vector<float> &values);
    void set_categorical_input(AutopilotCategoricalInput input, const vector<uint32_t> &values);

    uint32_t get_categorical_value(AutopilotCategoricalInput input) override;
    float get_numerical_value(AutopilotNumericalInput input) override;

    unique_ptr<AverageSource> get_average_source(const AverageDefinition &average) override;

private:
    unordered_map<AutopilotNumericalInput, vector<float>> numerical_inputs;
    unordered_map<AutopilotCategoricalInput, vector<uint32_t>> categorical_inputs;
    size_t ticks = 0;
};
