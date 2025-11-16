#pragma once

class AverageSource
{
public:
    virtual ~AverageSource() = default;

    virtual float get_current_average() = 0;
};
