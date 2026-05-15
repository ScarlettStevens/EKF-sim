classdef Validator
    % Lightweight validation helpers. Validation is disabled by default in Settings.
    methods (Static)
        function value = validateType(value, typeName)
            if ~isa(value, typeName)
                error("Expected value of type %s.", typeName)
            end
        end
        function value = validateSize(value, expectedSize)
            if ~isequal(size(value), expectedSize)
                error("Expected size [%s], got [%s].", num2str(expectedSize), num2str(size(value)))
            end
        end
        function value = validateString(value, validValues)
            value = string(value);
            if ~any(value == validValues)
                error("Invalid string value: %s.", value)
            end
        end
        function value = validateFieldTypes(value, ~)
            % Kept for compatibility with the original repo's structure.
        end
    end
end
