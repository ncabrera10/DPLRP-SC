package core;

import java.util.List;

import parameters.GlobalParameters;
import split.BestInsertor;


public class SequenceRouteHashCode implements RouteHashCode{

	@Override
	public int compute(Route r) {
		List<Integer> sequence=r.getRoute();
		StringBuilder sb=new StringBuilder(sequence.size()*2);
		for(Integer i:sequence){
			sb.append(i+",");
		}
		Object created_by = r.getAttribute(RouteAttribute.CREATED_BY);
		if(BestInsertor.CREATED_BY_WALK.equals(created_by)) { //Same requests as the driving insertion
			sb.append("walk");
		}
		if(BestInsertor.CREATED_BY_DRIVE.equals(created_by)) { //Same requests as a route of the split
			sb.append("drive");
		}
		return sb.toString().hashCode();
	}
}
