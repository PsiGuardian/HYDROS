# Scalar puff

`sampleScalarPuff` samples a free-space isotropic Gaussian pulse. Inputs use metres, seconds and kilograms. Wind is constant, variance grows by 2 D t and remaining mass decays exponentially. The integral over all space equals the remaining mass. This query does not advance a world. Walls, ground, ventilation, continuous emissions and sensory interpretation are outside this model. Use multiple externally scheduled pulses for a continuous source, with an explicit mass budget.
