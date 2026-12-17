classdef EV3V2MockIO < handle
    properties
        LastPacket
        Distance = 40
        Reflection = 50
        WrongCounter = false
        WrongType = false
        SignedBytes = false
        ReportPrefix = false
        StaleReplies = 0
    end
    methods
        function write(obj,p)
            obj.LastPacket=uint8(p(:).');
        end
        function b=read(obj)
            p=obj.LastPacket;
            assert(p(5)==0,'Expected direct command with reply.');
            n=double(p(6))/6;
            data=uint8([]);
            for k=1:n
                port=p(11+14*(k-1));
                if port==3, t=30; x=obj.Distance; else, t=29; x=obj.Reflection; end
                if obj.WrongType, t=0; end
                v=typecast(single(x),'uint8');
                [~,~,e]=computer; if e=='B', v=fliplr(v); end
                data=[data uint8([t 0]) v]; %#ok<AGROW>
            end
            id=p(3:4);
            if obj.WrongCounter || obj.StaleReplies>0
                id(1)=bitxor(id(1),uint8(1));
                if obj.StaleReplies>0, obj.StaleReplies=obj.StaleReplies-1; end
            end
            b=[uint8([numel(data)+3 0]) id uint8(2) data];
            if obj.ReportPrefix, b=[uint8(0) b]; end
            if obj.SignedBytes, b=typecast(b,'int8'); end
        end
    end
end
