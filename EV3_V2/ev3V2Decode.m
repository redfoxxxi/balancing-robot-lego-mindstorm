function values = ev3V2Decode(reply,counter,types)
% Decode exactly one EV3 direct reply; never accept an unrelated/stale packet.
b=uint8(reply(:).');
assert(numel(b)>=5,'EV3:V2Reply','Short or empty EV3 reply.');
n=double(b(1))+256*double(b(2));
id=double(b(3))+256*double(b(4));
assert(id==counter,'EV3:V2Reply','EV3 reply counter mismatch; close other USB clients and reconnect.');
assert(b(5)==2,'EV3:V2Reply','EV3 returned a direct-command error.');
assert(n==3+6*numel(types) && numel(b)>=n+2,'EV3:V2Reply','Incorrect EV3 reply length.');
values=nan(1,numel(types));
[~,~,endian]=computer;
for k=1:numel(types)
    g=6*(k-1);
    assert(b(6+g)==types(k),'EV3:V2Sensor','Wrong or missing sensor on requested port (expected type %d, received %d).',types(k),b(6+g));
    x=b(8+g:11+g);
    if endian=='B', x=fliplr(x); end
    values(k)=double(typecast(x,'single'));
    assert(isfinite(values(k)) && values(k)>=0,'EV3:V2Sensor','Sensor returned invalid data.');
    if types(k)==29
        assert(values(k)<=100,'EV3:V2Sensor','Reflectance outside 0-100.');
    else
        assert(values(k)<=255.1,'EV3:V2Sensor','Ultrasonic distance outside 0-255 cm.');
    end
end
end
