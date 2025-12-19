function support = get_support(a, b, d)
    aNo = 0; 
    bNo = 0; 
    Maxadotd = -1e300; 
    Minbdotd = 1e300;
	for i = 1:4
		adotd = dot(a(i, :), d); 
        if adotd > Maxadotd 
            Maxadotd = adotd; 
            aNo = i;
        end
        bdotd = dot(b(i, :), d); 
        if bdotd < Minbdotd 
            Minbdotd = bdotd; 
            bNo = i;
        end
    end 
    support = a(aNo, :) - b(bNo, :);
end