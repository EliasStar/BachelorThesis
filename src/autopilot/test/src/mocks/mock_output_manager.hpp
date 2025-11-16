#include <unordered_map>
#include <runtime/external/output_manager.hpp>

using namespace std;

class MockOutputManager : public OutputManager
{
public:
    void reset();
    void tick_and_print_outputs();

    void set_numerical_output(AutopilotNumericalOutput output, float value) override;

    const unordered_map<AutopilotNumericalOutput, float> &current_outputs = outputs;

private:
    unordered_map<AutopilotNumericalOutput, float> outputs;
    size_t ticks = 0;
};
