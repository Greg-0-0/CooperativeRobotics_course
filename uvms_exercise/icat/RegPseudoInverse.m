% Regularized Pseudo Inverse
% 
% This function computes the pseudo inverse of X, performing a singular
% value oriented regularization.
% The regularization factor decreases from threshold/100 to zero as the
% singular value increases from zero to threshold. Singular values at or
% above threshold are not regularized. The lambda input is currently unused.
% 
% Return values:
% - Xinv the computed regularized pseudo inverse
% - p a vector of the regularizing parameters
function [Xinv, p] = RegPseudoInverse(X, lambda, threshold)
    [U,S,V] = svd(X);
    sizeS = size(S);
    Sinv = zeros(sizeS(2), sizeS(1));
    for i = 1:min(sizeS)
        lambda_th = threshold/100;
        %p(i) = DecreasingBellShapedFunction(0, threshold, 0, lambda,
        %S(i,i)); original
        p(i) = DecreasingBellShapedFunction(0, threshold, 0, lambda_th, S(i,i));
        Sinv(i,i) = S(i,i)/(S(i,i)^2 + p(i));
    end
    Xinv = V*Sinv*U';
end