#pragma once

#include <algorithm>
#include <string>

#include <cbor.h>

using namespace std;

CBOR_INLINE_API bool cbor_value_is_number(const CborValue *value)
{
    CborType type = cbor_value_get_type(value);
    return type == CborIntegerType || type == CborDoubleType || type == CborFloatType || type == CborHalfFloatType;
}

CBOR_INLINE_API CborError cbor_value_get_number(const CborValue *value, float *result)
{
    CborError err = CborNoError;

    switch (cbor_value_get_type(value))
    {
    case CborIntegerType:
        if (cbor_value_is_unsigned_integer(value))
        {
            uint64_t val;
            err = cbor_value_get_uint64(value, &val);
            *result = static_cast<float>(val);
        }
        else
        {
            int64_t val;
            err = cbor_value_get_int64(value, &val);
            *result = static_cast<float>(val);
        }
        break;

    case CborDoubleType:
        double val;
        err = cbor_value_get_double(value, &val);
        *result = static_cast<float>(val);
        break;

    case CborFloatType:
        err = cbor_value_get_float(value, result);
        break;

    case CborHalfFloatType:
        err = cbor_value_get_half_float_as_float(value, result);
        break;

    default:
        // if not a number, undefined behavior like with other get functions
        // in our case do nothing
        break;
    }

    return err;
}

CBOR_INLINE_API CborError cbor_value_get_string(const CborValue *value, string *result)
{
    char *buffer;
    size_t len;

    CborError err = cbor_value_dup_text_string(value, &buffer, &len, nullptr);
    if (err != CborNoError)
        return err;

    *result = string(buffer, len);
    return err;
}

CBOR_INLINE_API CborError cbor_value_get_string_lower(const CborValue *value, string *result)
{
    CborError err = cbor_value_get_string(value, result);
    if (err != CborNoError)
        return err;

    transform(result->begin(), result->end(), result->begin(),
              [](uint8_t c)
              { return tolower(c); });

    return err;
}
