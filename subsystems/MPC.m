classdef MPC < matlab.System
    % Shrinking Horizon MPC Model Predictive Control Block

    properties(Nontunable)
        % Initial Prediction Horizon [N0]
        N0 = 25;
        % Sampling Time [τ]
        tau = 0.1;
        % Parameters [θ]
        theta = ones(9,1);
        % Integration Method: rk4 rk2 or euler
        method = "rk4";
        % MPC operation mode
        mpc_mode = "tracking"; % shrinking/tracking
        % Initial position [x0]
        x0 = [0 0 0 0 0 0 0 0 0 0 0 0]';
        % Fault mode [fmode]
        fmode = 1;
        % Initial guess X0
        Xinit = 0;
        % Initial guess U0
        Uinit = 0;
    end

    properties
        % State Weight Matrix [Qv]
        Q = diag([1 1 1 1 1 1]);
        % Control Action Weight Matrix [R]
        R = 1;
        % Terminal Weight Matrix [Sv]
        S = 10.*diag([1 1 1 1 1 1]);
        % Vertical Weight [V]
        V = 10;
    end

    properties(Constant)
        mode = "zxy_simplified";
    end
    
    properties(DiscreteState)
        % Memory of U for warm start
        Ukm1;
        % Memory of X for warm start
        Xkm1;
        % Shrinking window
        Nk;
    end
    
    methods(Access = protected)

        function [uk, dt, Nout] = stepImpl(obj, x, xref)
            disp("====================================");
            disp("Horizon size (Nk): "+obj.Nk);
            [n, m] = idx_from_mode(obj.mode);
            flag = 0;
            Tkm1 = obj.Nk*obj.tau;

            disp("Setting up functions...");
            switch lower(obj.mpc_mode)
                case "shrinking"
                    cost_f = @(X,U,T)safe_landing_cost(X, U, T, x, ...
                        obj.Q, obj.R, obj.S, obj.V);
                    bound_f = @()safe_landing_bound(n, m, obj.Nk, x, ...
                        xref, obj.fmode);
                case "tracking"
                    cost_f = @(X,U,T)tracking_cost(X, U, T, x, xref, obj.Q, obj.R, obj.V);
                    bound_f = @()tracking_bound(n, m, obj.Nk, obj.fmode);
            end
            dyn_f = @(X,U,T)dynamics_con(X,  u_ground_effect(X, thrust2u(U,obj.theta),obj.theta), T, ...
                        x, zeros(3,obj.Nk), obj.theta, obj.mode, obj.method);

            cnt = 0;
            recnt = 0;
            tic;
            while flag ~= 1
                recnt = recnt + 1;
                disp("Solving FHOCP... No. of tries: "+recnt);
                [Xk, Uk, ~, ~, flag] = FHOCP_step(obj.Xkm1(:,1:obj.Nk-1), obj.Ukm1(:,1:obj.Nk-1), Tkm1, ...
                    obj.Nk, cost_f, bound_f, dyn_f);
                cnt = cnt+1;
            end
            dt = toc;

            uk = Uk(:,1);
            obj.Xkm1(:,1:obj.Nk-1) = Xk;
            obj.Ukm1(:,1:obj.Nk-1) = Uk;

            if obj.Nk > 1 && lower(obj.mpc_mode) == "shrinking"
                disp("FHOCP solved!, shrinking the horizon...");
                obj.Nk = obj.Nk-1;
            end
            Nout = obj.Nk;
        end


        function n_in = getNumInputsImpl(~)
            % Define total number of input signals of the block
            n_in = 2;
        end

        function n_out = getNumOutputsImpl(~)
            % Define total number of output signal of the block
            n_out = 3;
        end

        function [os1, os2, os3] = getOutputSizeImpl(~)
            % Return the size of the output signal
            os1 = 4;
            os2 = 1;
            os3 = 1;
        end

        function [ot1, ot2, ot3] = getOutputDataTypeImpl(~)
            % Return data type of the output port. 
            % Choose between MATLAB Data types (e.g. "double", "int32", "uint64", etc.)
            ot1 = "double";
            ot2 = "double";
            ot3 = "double";
        end

        function [oc1, oc2, oc3] = isOutputComplexImpl(~)
            % Return true if the output signal is complex, false otherwise
            oc1 = false;
            oc2 = false;
            oc3 = false;
        end

        function [of1, of2, of3] = isOutputFixedSizeImpl(~)
            % Return true if the output signal has a fixed size, false otherwise
             of1 = true;
             of2 = true;
              of3 = true;

        end


        function sts = getSampleTimeImpl(obj)
            % Define the sampling time of the block.
            % This is a discrete-time block with sampling time specified by the user via the tau_s parameter
            sts = obj.createSampleTime("Type", "Discrete", "SampleTime", obj.tau);
        end

        
        
        function [sz,dt,cp] = getDiscreteStateSpecificationImpl(obj,name)
            % Return size, data type, and complexity of discrete-state specified in name
            if strcmp(name, 'Ukm1')
                sz = [4, obj.N0-1];          % Size of State1
                dt = "double";           % Type of State 1
                cp = 0;           % Complexity of State1
            end
            if strcmp(name, 'Xkm1')
                sz = [12, obj.N0-1];          % Size of State1
                dt = "double";           % Type of State 1
                cp = 0;           % Complexity of State1
            end
            if strcmp(name, 'Nk')
                sz = 1;          % Size of State1
                dt = "double";           % Type of State 1
                cp = 0;           % Complexity of State1
            end
        end
        
        
        function resetImpl(obj)
            % Get n and m
            [n, m] = idx_from_mode(obj.mode);
            if isequal(size(obj.Xinit), [n, obj.N0-1])
                obj.Xkm1 = obj.Xinit;
            else
                obj.Xkm1 = zeros(n, obj.N0-1);
            end
            if isequal(size(obj.Uinit), [m, obj.N0-1])
                obj.Ukm1 = obj.Uinit;
            else
                obj.Ukm1 = zeros(m, obj.N0-1);
            end
            
            % Start the shrinking window with Nk = N0
            obj.Nk = obj.N0;
        end
    end
end
