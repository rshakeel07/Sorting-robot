#include "vex.h"

using namespace vex;

// sets every entry in a box array to 0
void fillarray(double arr[ARRLENGTH][BOXDATA])
{
    for (int i = 0; i < ARRLENGTH; i++)
    {
        for (int j = 0; j < BOXDATA; j++)
        {
            arr[i][j] = 0.0;
        }
    }
}
