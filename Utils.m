classdef Utils
    methods (Static)
        function stateAtTimes = resampleStateHistory(timeHistory, stateHistory, sampleTimes)
            n=size(stateHistory,1); stateAtTimes=zeros(n,length(sampleTimes));
            for i=1:n
                stateAtTimes(i,:) = interp1(timeHistory, stateHistory(i,:), sampleTimes, 'linear', 'extrap');
            end
        end
        function flag = isIntegratorStepTooCoarse(sensorArray, stepPeriod)
            flag=false;
            for i=1:length(sensorArray)
                if stepPeriod > sensorArray{i}.samplePeriod
                    flag=true; return
                end
            end
        end
        function nMeasMax = findLongestSensorMeas(sensorArray)
            nMeasMax=0;
            for i=1:length(sensorArray)
                nMeasMax=max(nMeasMax, sensorArray{i}.nMeas);
            end
        end
    end
end
