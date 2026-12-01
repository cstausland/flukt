// The FMI 3.0 functions that Flukt's FMUs do not support: every importer may look for them,
// so each is defined and reports that it is not supported. Written from the signatures in
// third_party/fmi/headers/fmi3FunctionTypes.h. Included by flukt_fmu.cpp.

fmi3Status fmi3EnterEventMode(fmi3Instance instance) {
    return to3(unsupported(instance, "fmi3EnterEventMode"));
}

fmi3Status fmi3GetFloat32(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, fmi3Float32[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3GetFloat32"));
}

fmi3Status fmi3GetInt8(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, fmi3Int8[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3GetInt8"));
}

fmi3Status fmi3GetUInt8(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, fmi3UInt8[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3GetUInt8"));
}

fmi3Status fmi3GetInt16(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, fmi3Int16[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3GetInt16"));
}

fmi3Status fmi3GetUInt16(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, fmi3UInt16[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3GetUInt16"));
}

fmi3Status fmi3GetInt32(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, fmi3Int32[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3GetInt32"));
}

fmi3Status fmi3GetUInt32(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, fmi3UInt32[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3GetUInt32"));
}

fmi3Status fmi3GetInt64(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, fmi3Int64[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3GetInt64"));
}

fmi3Status fmi3GetUInt64(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, fmi3UInt64[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3GetUInt64"));
}

fmi3Status fmi3GetBoolean(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, fmi3Boolean[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3GetBoolean"));
}

fmi3Status fmi3GetString(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, fmi3String[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3GetString"));
}

fmi3Status fmi3GetBinary(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, size_t[], fmi3Binary[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3GetBinary"));
}

fmi3Status fmi3GetClock(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, fmi3Clock[]) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3GetClock"));
}

fmi3Status fmi3SetFloat32(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, const fmi3Float32[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3SetFloat32"));
}

fmi3Status fmi3SetInt8(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, const fmi3Int8[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3SetInt8"));
}

fmi3Status fmi3SetUInt8(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, const fmi3UInt8[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3SetUInt8"));
}

fmi3Status fmi3SetInt16(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, const fmi3Int16[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3SetInt16"));
}

fmi3Status fmi3SetUInt16(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, const fmi3UInt16[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3SetUInt16"));
}

fmi3Status fmi3SetInt32(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, const fmi3Int32[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3SetInt32"));
}

fmi3Status fmi3SetUInt32(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, const fmi3UInt32[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3SetUInt32"));
}

fmi3Status fmi3SetInt64(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, const fmi3Int64[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3SetInt64"));
}

fmi3Status fmi3SetUInt64(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, const fmi3UInt64[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3SetUInt64"));
}

fmi3Status fmi3SetBoolean(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, const fmi3Boolean[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3SetBoolean"));
}

fmi3Status fmi3SetString(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, const fmi3String[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3SetString"));
}

fmi3Status fmi3SetBinary(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, const size_t[], const fmi3Binary[], size_t) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3SetBinary"));
}

fmi3Status fmi3SetClock(fmi3Instance instance, const fmi3ValueReference[], size_t nValueReferences, const fmi3Clock[]) {
    return nValueReferences == 0 ? fmi3OK : to3(unsupported(instance, "fmi3SetClock"));
}

fmi3Status fmi3GetNumberOfVariableDependencies(fmi3Instance instance, fmi3ValueReference, size_t*) {
    return to3(unsupported(instance, "fmi3GetNumberOfVariableDependencies"));
}

fmi3Status fmi3GetVariableDependencies(fmi3Instance instance, fmi3ValueReference, size_t[], fmi3ValueReference[], size_t[], fmi3DependencyKind[], size_t) {
    return to3(unsupported(instance, "fmi3GetVariableDependencies"));
}

fmi3Status fmi3GetFMUState(fmi3Instance instance, fmi3FMUState*) {
    return to3(unsupported(instance, "fmi3GetFMUState"));
}

fmi3Status fmi3SetFMUState(fmi3Instance instance, fmi3FMUState) {
    return to3(unsupported(instance, "fmi3SetFMUState"));
}

fmi3Status fmi3FreeFMUState(fmi3Instance instance, fmi3FMUState*) {
    return to3(unsupported(instance, "fmi3FreeFMUState"));
}

fmi3Status fmi3SerializedFMUStateSize(fmi3Instance instance, fmi3FMUState, size_t*) {
    return to3(unsupported(instance, "fmi3SerializedFMUStateSize"));
}

fmi3Status fmi3SerializeFMUState(fmi3Instance instance, fmi3FMUState, fmi3Byte[], size_t) {
    return to3(unsupported(instance, "fmi3SerializeFMUState"));
}

fmi3Status fmi3DeserializeFMUState(fmi3Instance instance, const fmi3Byte[], size_t, fmi3FMUState*) {
    return to3(unsupported(instance, "fmi3DeserializeFMUState"));
}

fmi3Status fmi3GetDirectionalDerivative(fmi3Instance instance, const fmi3ValueReference[], size_t, const fmi3ValueReference[], size_t, const fmi3Float64[], size_t, fmi3Float64[], size_t) {
    return to3(unsupported(instance, "fmi3GetDirectionalDerivative"));
}

fmi3Status fmi3GetAdjointDerivative(fmi3Instance instance, const fmi3ValueReference[], size_t, const fmi3ValueReference[], size_t, const fmi3Float64[], size_t, fmi3Float64[], size_t) {
    return to3(unsupported(instance, "fmi3GetAdjointDerivative"));
}

fmi3Status fmi3EnterConfigurationMode(fmi3Instance instance) {
    return to3(unsupported(instance, "fmi3EnterConfigurationMode"));
}

fmi3Status fmi3ExitConfigurationMode(fmi3Instance instance) {
    return to3(unsupported(instance, "fmi3ExitConfigurationMode"));
}

fmi3Status fmi3GetIntervalDecimal(fmi3Instance instance, const fmi3ValueReference[], size_t, fmi3Float64[], fmi3IntervalQualifier[]) {
    return to3(unsupported(instance, "fmi3GetIntervalDecimal"));
}

fmi3Status fmi3GetIntervalFraction(fmi3Instance instance, const fmi3ValueReference[], size_t, fmi3UInt64[], fmi3UInt64[], fmi3IntervalQualifier[]) {
    return to3(unsupported(instance, "fmi3GetIntervalFraction"));
}

fmi3Status fmi3GetShiftDecimal(fmi3Instance instance, const fmi3ValueReference[], size_t, fmi3Float64[]) {
    return to3(unsupported(instance, "fmi3GetShiftDecimal"));
}

fmi3Status fmi3GetShiftFraction(fmi3Instance instance, const fmi3ValueReference[], size_t, fmi3UInt64[], fmi3UInt64[]) {
    return to3(unsupported(instance, "fmi3GetShiftFraction"));
}

fmi3Status fmi3SetIntervalDecimal(fmi3Instance instance, const fmi3ValueReference[], size_t, const fmi3Float64[]) {
    return to3(unsupported(instance, "fmi3SetIntervalDecimal"));
}

fmi3Status fmi3SetIntervalFraction(fmi3Instance instance, const fmi3ValueReference[], size_t, const fmi3UInt64[], const fmi3UInt64[]) {
    return to3(unsupported(instance, "fmi3SetIntervalFraction"));
}

fmi3Status fmi3SetShiftDecimal(fmi3Instance instance, const fmi3ValueReference[], size_t, const fmi3Float64[]) {
    return to3(unsupported(instance, "fmi3SetShiftDecimal"));
}

fmi3Status fmi3SetShiftFraction(fmi3Instance instance, const fmi3ValueReference[], size_t, const fmi3UInt64[], const fmi3UInt64[]) {
    return to3(unsupported(instance, "fmi3SetShiftFraction"));
}

fmi3Status fmi3EvaluateDiscreteStates(fmi3Instance instance) {
    return to3(unsupported(instance, "fmi3EvaluateDiscreteStates"));
}

fmi3Status fmi3UpdateDiscreteStates(fmi3Instance instance, fmi3Boolean*, fmi3Boolean*, fmi3Boolean*, fmi3Boolean*, fmi3Boolean*, fmi3Float64*) {
    return to3(unsupported(instance, "fmi3UpdateDiscreteStates"));
}

fmi3Status fmi3EnterContinuousTimeMode(fmi3Instance instance) {
    return to3(unsupported(instance, "fmi3EnterContinuousTimeMode"));
}

fmi3Status fmi3CompletedIntegratorStep(fmi3Instance instance, fmi3Boolean, fmi3Boolean*, fmi3Boolean*) {
    return to3(unsupported(instance, "fmi3CompletedIntegratorStep"));
}

fmi3Status fmi3SetTime(fmi3Instance instance, fmi3Float64) {
    return to3(unsupported(instance, "fmi3SetTime"));
}

fmi3Status fmi3SetContinuousStates(fmi3Instance instance, const fmi3Float64[], size_t) {
    return to3(unsupported(instance, "fmi3SetContinuousStates"));
}

fmi3Status fmi3GetContinuousStateDerivatives(fmi3Instance instance, fmi3Float64[], size_t) {
    return to3(unsupported(instance, "fmi3GetContinuousStateDerivatives"));
}

fmi3Status fmi3GetEventIndicators(fmi3Instance instance, fmi3Float64[], size_t) {
    return to3(unsupported(instance, "fmi3GetEventIndicators"));
}

fmi3Status fmi3GetContinuousStates(fmi3Instance instance, fmi3Float64[], size_t) {
    return to3(unsupported(instance, "fmi3GetContinuousStates"));
}

fmi3Status fmi3GetNominalsOfContinuousStates(fmi3Instance instance, fmi3Float64[], size_t) {
    return to3(unsupported(instance, "fmi3GetNominalsOfContinuousStates"));
}

fmi3Status fmi3GetNumberOfEventIndicators(fmi3Instance instance, size_t*) {
    return to3(unsupported(instance, "fmi3GetNumberOfEventIndicators"));
}

fmi3Status fmi3GetNumberOfContinuousStates(fmi3Instance instance, size_t*) {
    return to3(unsupported(instance, "fmi3GetNumberOfContinuousStates"));
}

fmi3Status fmi3GetOutputDerivatives(fmi3Instance instance, const fmi3ValueReference[], size_t, const fmi3Int32[], fmi3Float64[], size_t) {
    return to3(unsupported(instance, "fmi3GetOutputDerivatives"));
}

fmi3Status fmi3ActivateModelPartition(fmi3Instance instance, fmi3ValueReference, fmi3Float64) {
    return to3(unsupported(instance, "fmi3ActivateModelPartition"));
}
