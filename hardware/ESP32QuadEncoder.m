classdef ESP32QuadEncoder < matlab.System & coder.ExternalDependency
    % ESP32QuadEncoder  IRAM-safe 4x quadrature encoder reader for ESP32.
    % Uses INPUT_PULLUP, atomic GPIO register sampling, and a 4x state table
    % matching hardware/encoder_test/encoder_test.ino.

    properties (Nontunable)
        EncoderIndex = 0
        PinA = 19
        PinB = 18
    end

    methods
        function obj = ESP32QuadEncoder(varargin)
            setProperties(obj, nargin, varargin{:});
        end
    end

    methods (Access = protected)
        function setupImpl(obj)
            if ~coder.target('MATLAB')
                coder.cinclude('esp32_quad_encoder.h');
                coder.ceval('esp32_quad_enc_init', ...
                    uint8(obj.EncoderIndex), uint8(obj.PinA), uint8(obj.PinB));
            end
        end

        function counts = stepImpl(obj)
            counts = int32(0);
            if ~coder.target('MATLAB')
                coder.cinclude('esp32_quad_encoder.h');
                counts = coder.ceval('esp32_quad_enc_read', uint8(obj.EncoderIndex));
            end
        end

        function releaseImpl(obj)
            if ~coder.target('MATLAB')
                coder.cinclude('esp32_quad_encoder.h');
                coder.ceval('esp32_quad_enc_release', uint8(obj.EncoderIndex));
            end
        end

        function num = getNumInputsImpl(~)
            num = 0;
        end

        function num = getNumOutputsImpl(~)
            num = 1;
        end

        function sz = getOutputSizeImpl(~)
            sz = [1 1];
        end

        function dt = getOutputDataTypeImpl(~)
            dt = 'int32';
        end

        function c = isOutputComplexImpl(~)
            c = false;
        end

        function f = isOutputFixedSizeImpl(~)
            f = true;
        end

        function st = getSampleTimeImpl(obj)
            st = createSampleTime(obj, 'Type', 'Inherited');
        end
    end

    methods (Static)
        function name = getDescriptiveName()
            name = 'ESP32 Quadrature Encoder (4x IRAM)';
        end

        function tf = isSupportedContext(~)
            tf = true;
        end

        function updateBuildInfo(buildInfo, ~)
            hwDir = fileparts(mfilename('fullpath'));
            buildInfo.addIncludePaths(hwDir);
            buildInfo.addIncludeFiles('esp32_quad_encoder.h', hwDir);
            buildInfo.addSourcePaths(hwDir);
            buildInfo.addSourceFiles('esp32_quad_encoder.cpp', hwDir);
        end
    end
end
