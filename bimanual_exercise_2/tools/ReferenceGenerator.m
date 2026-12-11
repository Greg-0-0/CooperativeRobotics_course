function xbar_o = ReferenceGenerator( wTt,  tTo)

    feedbackGain = 1;
    wTo = wTt*tTo;
    [angErr, linErr] = CartesianError(wTo, wTt);
    xbar_o = [Saturate(feedbackGain*angErr, 0.3); Saturate(feedbackGain*linErr, 0.3)];

end

