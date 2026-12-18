classdef EV3V3MockIO < handle
    % No hardware: synthetic encoder data for both read formats.
    properties
        LastPacket
        CountB = -42
        CountC = 123
        TypeB = 7
        TypeC = 8
        WrongCounter = false
        ReportPrefix = false
        SignedBytes = false
        RejectNext = false
    end
    methods
        function write(obj,p)
            obj.LastPacket=uint8(p(:).');
        end
        function reply=read(obj)
            p=obj.LastPacket;
            assert(p(5)==0);
            data=uint8([]);id=p(3:4);
            if obj.WrongCounter,id(1)=bitxor(id(1),uint8(1));end
            if obj.RejectNext
                obj.RejectNext=false;reply=[uint8([3 0]) id uint8(4)];return
            end
            if p(8)==153
                assert(mod(p(6),6)==0);
                for i=1:double(p(6))/6
                    address=p(11+14*(i-1));
                    if address==17,count=obj.CountB;t=obj.TypeB;else,assert(address==18);count=obj.CountC;t=obj.TypeC;end
                    b=typecast(single(count),'uint8');[~,~,e]=computer;if e=='B',b=fliplr(b);end
                    data=[data uint8([t 0]) b]; %#ok<AGROW>
                end
            else
                assert(p(8)==168&&mod(p(6),5)==0);
                for i=1:double(p(6))/5
                    address=p(10+5*(i-1));
                    if address==1,count=obj.CountB;else,assert(address==2);count=obj.CountC;end
                    b=typecast(int32(count),'uint8');[~,~,e]=computer;if e=='B',b=fliplr(b);end
                    data=[data b uint8(0)]; %#ok<AGROW>
                end
            end
            reply=[uint8([3+numel(data) 0]) id uint8(2) data];
            if obj.ReportPrefix,reply=[uint8(0) reply];end
            if obj.SignedBytes,reply=typecast(reply,'int8');end
        end
    end
end
